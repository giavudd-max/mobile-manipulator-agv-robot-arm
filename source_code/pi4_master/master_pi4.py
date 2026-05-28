import asyncio
import json
import math
import threading
import time
import serial

import cv2
import numpy as np
import websockets

from config import (
    MARKER_LENGTH,
    ARUCO_DICT,
    TARGET_IDS_PRIORITY,
    FRAME_WIDTH,
    FRAME_HEIGHT,
    FRAME_RATE,
    FRAME_ROTATION,
    CAMERA_MATRIX_FILE,
    DIST_COEFFS_FILE,
    PI_HOST,
    TCP_RESPONSE_TIMEOUT_SEC,
    SMOOTH_ALPHA,
    SHOW_AXES,
    WINDOW_NAME,
    PI_ARM_PORT,
    PI_AGV_PORT,
    PI_WS_PORT,
    PICK_DISTANCE_MIN_MM,
    PICK_DISTANCE_MAX_MM,
    PICK_DISTANCE_TARGET_MM,
    DROP_POSITIONS_BY_ID,
)
from camera_pi import CameraPi
from aruco_utils import create_aruco_detector, estimate_pose_single_marker, ema_update
from coordinate_transform import marker_pose_to_robot, is_inside_workspace
from tcp_server import TCPCommandServer


# =====================================================================
# PI4 MASTER: KẾT HỢP GUI + AGV + CAMERA + CÁNH TAY ROBOT
# =====================================================================
# Luồng kết nối:
# - Laptop GUI  -> Pi4 bằng WebSocket port 8765.
# - ESP32 AGV   -> Pi4 bằng USB Serial qua dây nạp code.
# - Pico Arm    -> Pi4 bằng TCP client, Pi4 nghe port 5000.
#
# Lệnh tay máy giữ đúng yêu cầu: chỉ gửi ID và X, Y, Z. Không gửi Euler.
# Pickup: P,ID,x,y,z
# Drop  : D,ID,x,y,z
# =====================================================================


def draw_text(frame_bgr, lines, x, y, color=(0, 255, 255)):
    for idx, text in enumerate(lines):
        cv2.putText(
            frame_bgr,
            text,
            (x, y + idx * 20),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.52,
            color,
            2,
        )


class GlobalState:
    def __init__(self):
        self.stage = "IDLE"
        self.full_mission = []
        self.target_ids = list(TARGET_IDS_PRIORITY)
        self.target_id = None
        self.picked_ids = []
        self.no_more_objects = False
        self.no_more_objects_after_this = False

        self.agv_done = False
        self.arm_done = False
        self.stop_requested = False

        self.agv_odom_x = 0.0
        self.agv_odom_y = 0.0
        self.agv_odom_yaw = 0.0

        self.arm_target_pose = None
        self.last_pick_pose_by_id = {}
        self.latest_marker_pose_by_id = {}

        self.pick_mission_template = None
        self.split_mission_template = None
        self.return_mission_template = None

        # GUI UCS moi: moi lan nhan full_mission moi se gui RESET xuong ESP32
        # de dat pose xe ve dung diem START do nguoi dung cham tren ban do.
        self.agv_start_reset_sent = False

    def reset_runtime(self):
        self.stage = "IDLE"
        self.target_id = None
        self.picked_ids = []
        self.no_more_objects = False
        self.no_more_objects_after_this = False
        self.agv_done = False
        self.arm_done = False
        self.stop_requested = False
        self.arm_target_pose = None
        self.last_pick_pose_by_id = {}
        self.latest_marker_pose_by_id = {}
        self.agv_start_reset_sent = False

    def load_full_mission(self, missions):
        self.reset_runtime()
        self.full_mission = missions or []
        if len(self.full_mission) >= 3:
            self.pick_mission_template = self.full_mission[0]
            self.split_mission_template = self.full_mission[1]
            self.return_mission_template = self.full_mission[2]
        else:
            self.pick_mission_template = None
            self.split_mission_template = None
            self.return_mission_template = None


G_STATE = GlobalState()


class AGVSerialServer:
    """
    Giao tiếp ESP32 AGV qua dây USB nạp code.
    Pi4 mở cổng /dev/ttyUSB0 hoặc /dev/ttyACM0 bằng pyserial.
    ESP32 đọc/ghi bằng sys.stdin/sys.stdout trong MicroPython.
    """
    def __init__(self, port='/dev/ttyUSB0', baudrate=115200, reconnect_delay=2.0):
        self.port = port
        self.baudrate = baudrate
        self.reconnect_delay = reconnect_delay
        self.serial_conn = None
        self.connected = False
        self.loop = None
        self.running = False
        self._write_lock = threading.Lock()
        self._read_thread = None

    async def start(self):
        self.running = True

        while self.running:
            if self.connected and self.serial_conn is not None:
                await asyncio.sleep(1)
                continue

            try:
                self.serial_conn = serial.Serial(
                    self.port,
                    self.baudrate,
                    timeout=1,
                    write_timeout=1,
                )

                # Mở cổng USB serial thường làm ESP32 reset.
                # Đợi main.py trên ESP32 chạy lại rồi mới báo connected.
                time.sleep(2.0)

                try:
                    self.serial_conn.reset_input_buffer()
                    self.serial_conn.reset_output_buffer()
                except Exception:
                    pass

                self.connected = True
                print(f"[AGV Serial] ESP32 da ket noi qua {self.port}")
                await broadcast_ws({"type": "esp_status", "connected": True})
                await broadcast_ws({
                    "type": "log",
                    "message": f"ESP32 AGV da ket noi USB Serial qua {self.port}."
                })

                self._read_thread = threading.Thread(target=self._read_loop, daemon=True)
                self._read_thread.start()

            except Exception as e:
                self.connected = False
                self.serial_conn = None
                print("[AGV Serial] Chua mo duoc cong Serial:", e)
                await broadcast_ws({"type": "esp_status", "connected": False})
                await asyncio.sleep(self.reconnect_delay)

        self._close_serial()

    def _close_serial(self):
        try:
            if self.serial_conn is not None:
                self.serial_conn.close()
        except Exception:
            pass
        self.serial_conn = None
        self.connected = False

    def _read_loop(self):
        while self.running and self.serial_conn is not None and self.serial_conn.is_open:
            try:
                raw = self.serial_conn.readline()
                if not raw:
                    continue

                line = raw.decode("utf-8", errors="ignore").strip()
                if not line:
                    continue

                if self.loop and self.loop.is_running():
                    asyncio.run_coroutine_threadsafe(self.handle_line(line), self.loop)

            except Exception as e:
                print("[AGV Serial] Loi doc:", e)
                break

        self._close_serial()

        if self.loop and self.loop.is_running():
            asyncio.run_coroutine_threadsafe(
                broadcast_ws({"type": "esp_status", "connected": False}), self.loop
            )
            asyncio.run_coroutine_threadsafe(
                broadcast_ws({"type": "log", "message": "ESP32 AGV da ngat USB Serial. Dang thu ket noi lai..."}),
                self.loop,
            )

    async def handle_line(self, line):
        if line.startswith("ODOM,"):
            parts = line.split(",")
            if len(parts) >= 4:
                try:
                    G_STATE.agv_odom_x = float(parts[1])
                    G_STATE.agv_odom_y = float(parts[2])
                    G_STATE.agv_odom_yaw = float(parts[3])
                    await broadcast_ws({
                        "type": "pose",
                        "x": G_STATE.agv_odom_x,
                        "y": G_STATE.agv_odom_y,
                        "yaw": G_STATE.agv_odom_yaw,
                        "source": "esp",
                    })
                except Exception:
                    await broadcast_ws({"type": "log", "message": "AGV ODOM loi: " + line})

        elif line.startswith("DONE"):
            G_STATE.agv_done = True
            await broadcast_ws({"type": "log", "message": "ESP32 bao " + line})

        elif line.startswith("LOG,"):
            await broadcast_ws({"type": "log", "message": line[4:]})

        elif line.startswith("ACK,"):
            await broadcast_ws({"type": "log", "message": "AGV " + line})

        elif line.startswith("ERROR,"):
            await broadcast_ws({"type": "log", "message": "AGV " + line})

        else:
            # Boot log / REPL log / debug print tu ESP32
            await broadcast_ws({"type": "log", "message": "AGV: " + line})

    async def send_line(self, text):
        if (
            not self.connected
            or self.serial_conn is None
            or not self.serial_conn.is_open
        ):
            return False, "ESP32 chua ket noi USB Serial"

        try:
            if not text.endswith("\n"):
                text += "\n"

            with self._write_lock:
                self.serial_conn.write(text.encode("utf-8"))
                self.serial_conn.flush()

            return True, "OK"

        except Exception as e:
            self._close_serial()
            return False, str(e)

WS_CLIENTS = set()

# Doi thanh /dev/ttyACM0 neu lenh `ls /dev/ttyUSB* /dev/ttyACM*` hien ESP32 o ACM0.
AGV_SERIAL_PORT = '/dev/ttyUSB0'
AGV_SERIAL_BAUDRATE = 115200
AGV_SERVER = AGVSerialServer(port=AGV_SERIAL_PORT, baudrate=AGV_SERIAL_BAUDRATE)


async def broadcast_ws(data):
    if not WS_CLIENTS:
        return
    msg = json.dumps(data, ensure_ascii=False)
    dead = []
    for ws in list(WS_CLIENTS):
        try:
            await ws.send(msg)
        except Exception:
            dead.append(ws)
    for ws in dead:
        WS_CLIENTS.discard(ws)


async def ws_handler(websocket):
    WS_CLIENTS.add(websocket)
    await websocket.send(json.dumps({"type": "esp_status", "connected": AGV_SERVER.connected}, ensure_ascii=False))
    await websocket.send(json.dumps({"type": "log", "message": "Pi4 WebSocket da san sang."}, ensure_ascii=False))
    try:
        async for msg in websocket:
            try:
                data = json.loads(msg)
            except Exception:
                await websocket.send(json.dumps({"type": "log", "message": "JSON GUI khong hop le."}, ensure_ascii=False))
                continue

            if data.get("type") == "full_mission":
                missions = data.get("missions", [])
                G_STATE.stop_requested = False
                G_STATE.load_full_mission(missions)
                await broadcast_ws({"type": "mission_echo", "missions": missions})
                if G_STATE.pick_mission_template and G_STATE.split_mission_template and G_STATE.return_mission_template:
                    G_STATE.stage = "START_AGV_PICKUP"
                    await broadcast_ws({
                        "type": "log",
                        "message": "Da nhan full_mission tu GUI UCS. Se RESET pose ESP32 ve diem START roi bat dau ID 0."
                    })
                else:
                    G_STATE.stage = "IDLE"
                    await broadcast_ws({"type": "log", "message": "full_mission thieu du lieu pickup/split/return."})

            elif data.get("type") == "stop":
                G_STATE.stop_requested = False
                G_STATE.stage = "IDLE"
                ok_stop, info_stop = await AGV_SERVER.send_line("<STOP>")
                await broadcast_ws({
                    "type": "log",
                    "message": "Da gui STOP xuong ESP32: {}".format(info_stop)
                })

            elif data.get("type") == "continue":
                # STOP hien tai la dung an toan/khẩn cap: ESP32 da dung motor va Pi4 dua stage ve IDLE.
                # De chay lai an toan voi GUI UCS, bam BAT DAU de gui lai full_mission moi.
                G_STATE.stop_requested = False
                await broadcast_ws({
                    "type": "log",
                    "message": "Da nhan CONTINUE. STOP dang la dung an toan; vui long bam BAT DAU de gui lai mission neu muon chay tiep."
                })
    finally:
        WS_CLIENTS.discard(websocket)


async def ws_main():
    async with websockets.serve(ws_handler, PI_HOST, PI_WS_PORT):
        print("[WS] Dang nghe GUI tai {}:{}".format(PI_HOST, PI_WS_PORT))
        await asyncio.Future()


def start_async_servers():
    AGV_SERVER.loop = asyncio.new_event_loop()
    asyncio.set_event_loop(AGV_SERVER.loop)
    async def runner():
        await asyncio.gather(
            AGV_SERVER.start(),
            ws_main(),
        )
    AGV_SERVER.loop.run_until_complete(runner())


def run_coro_from_vision(coro):
    try:
        loop = AGV_SERVER.loop
        if loop is not None:
            return asyncio.run_coroutine_threadsafe(coro, loop)
    except Exception:
        pass
    return None


def ws_log(message):
    fut = run_coro_from_vision(broadcast_ws({"type": "log", "message": message}))
    return fut


def validate_mission_path(mission):
    """Kiem tra mission GUI gui xuong truoc khi dua cho ESP32.

    Path AGV dung don vi met theo he toa do ban do GUI:
    +X huong len/truoc, +Y sang trai, goc toa do co dinh o tam map.
    """
    if not isinstance(mission, dict):
        raise ValueError("mission khong phai dict")

    path = mission.get("path", [])
    if not isinstance(path, list) or len(path) < 2:
        raise ValueError("path phai co it nhat 2 diem")

    clean_path = []
    for idx, p in enumerate(path):
        if not isinstance(p, (list, tuple)) or len(p) < 2:
            raise ValueError("diem path #{} khong hop le".format(idx))
        x = float(p[0])
        y = float(p[1])
        if math.isnan(x) or math.isnan(y) or math.isinf(x) or math.isinf(y):
            raise ValueError("diem path #{} co toa do NaN/Inf".format(idx))
        clean_path.append([x, y])

    final_yaw = float(mission.get("final_yaw", 0.0))
    mission_type = str(mission.get("type", "path"))
    return mission_type, final_yaw, clean_path


def format_mission_command(mission):
    mission_type, final_yaw, path = validate_mission_path(mission)
    fields = ["<MISSION", mission_type, str(float(final_yaw))]
    for x, y in path:
        fields.append(str(float(x)))
        fields.append(str(float(y)))
    return ",".join(fields) + ">"


def format_reset_command_from_mission(mission, start_yaw_deg=0.0):
    # RESET dat pose ESP32 ve diem START cua mission pickup.
    # Diem START la diem nguoi dung cham tren GUI, KHONG phai goc toa do map.
    _mission_type, _final_yaw, path = validate_mission_path(mission)
    x0, y0 = path[0]
    return "<RESET,{:.6f},{:.6f},{:.6f}>".format(float(x0), float(y0), float(start_yaw_deg))


def mission_with_current_start(template):
    # Khi xe vừa căn chỉnh để gắp, vị trí hiện tại có thể lệch khỏi điểm đầu path cũ.
    # Ta giữ path cũ nhưng thêm vị trí hiện tại làm điểm đầu để xe tự nhập lại path.
    path = template.get("path", [])
    if not path:
        return template
    new_path = [[G_STATE.agv_odom_x, G_STATE.agv_odom_y]]
    if len(path) >= 2:
        new_path.extend(path[1:])
    else:
        new_path.extend(path)
    return {
        "type": template.get("type", "path"),
        "path": new_path,
        "final_yaw": template.get("final_yaw", G_STATE.agv_odom_yaw),
    }


def send_reset_to_agv_from_mission(mission, start_yaw_deg=0.0):
    try:
        cmd = format_reset_command_from_mission(mission, start_yaw_deg=start_yaw_deg)
    except Exception as e:
        return False, "RESET mission loi: {}".format(e)

    fut = run_coro_from_vision(AGV_SERVER.send_line(cmd))
    if fut is None:
        return False, "Async server chua san sang"
    try:
        return fut.result(timeout=1.0)
    except Exception as e:
        return False, str(e)


def send_mission_to_agv(mission):
    try:
        cmd = format_mission_command(mission)
    except Exception as e:
        return False, "Mission khong hop le: {}".format(e)

    fut = run_coro_from_vision(AGV_SERVER.send_line(cmd))
    if fut is None:
        return False, "Async server chua san sang"
    try:
        return fut.result(timeout=1.0)
    except Exception as e:
        return False, str(e)


def send_stop_to_agv():
    fut = run_coro_from_vision(AGV_SERVER.send_line("<STOP>"))
    if fut is None:
        return False, "Async server chua san sang"
    try:
        return fut.result(timeout=1.0)
    except Exception as e:
        return False, str(e)


def make_adjust_mission(pose_smooth):
    """
    Hàm tạo chuỗi lệnh điều hướng phụ (adjust) cho AGV trong quá trình Visual Servoing.
    Khi vật thể (ArUco marker) nằm ngoài khoảng cách gắp lý tưởng, hàm này sẽ tính toán
    tọa độ mới để AGV tiến lại gần hoặc lùi ra xa sao cho khoảng cách tới vật đạt chuẩn.
    """
    px_cam = float(pose_smooth[0])
    py_cam = float(pose_smooth[1])
    
    # Khoảng cách từ camera đến vật thể (camera distance)
    dist_cam = math.sqrt(px_cam * px_cam + py_cam * py_cam)
    if dist_cam < 1.0: 
        return None

    # Tính độ lệch khoảng cách (off_d) dựa trên cự ly camera hiện tại và mục tiêu
    off_d = dist_cam - PICK_DISTANCE_TARGET_MM
    
    # Bù trừ khoảng cách (offset): Trừ đi 45mm trên trục X để lấy tâm quay của AGV.
    # Dùng tâm quay AGV này để tính hướng (vector chỉ phương) di chuyển cho chính xác.
    px_wheel = px_cam - 45
    py_wheel = py_cam
    dist_wheel = math.sqrt(px_wheel * px_wheel + py_wheel * py_wheel)
    if dist_wheel < 1.0: 
        return None

    # Phân bổ khoảng cách cần di chuyển (off_d) lên 2 trục X, Y theo hướng từ tâm bánh xe.
    off_x_robot_mm = off_d * (px_wheel / dist_wheel)
    off_y_robot_mm = off_d * (py_wheel / dist_wheel)

    # Lấy góc hướng (Yaw) hiện tại của AGV từ dữ liệu Odometry và đổi sang radian.
    yaw_rad = math.radians(G_STATE.agv_odom_yaw)
    
    # ====================================================================================
    # PHÉP BIẾN ĐỔI HỆ TỌA ĐỘ (Rotation Matrix 2D)
    # ====================================================================================
    # Chuyển vector dịch chuyển từ Hệ tọa độ địa phương (Robot Frame) sang Hệ tọa độ toàn cục (Map Frame).
    # Công thức nhân ma trận xoay 2D:
    # [dx_map] = [ cos(yaw)  -sin(yaw) ] * [off_x_robot]
    # [dy_map]   [ sin(yaw)   cos(yaw) ]   [off_y_robot]
    global_dx_mm = off_x_robot_mm * math.cos(yaw_rad) - off_y_robot_mm * math.sin(yaw_rad)
    global_dy_mm = off_x_robot_mm * math.sin(yaw_rad) + off_y_robot_mm * math.cos(yaw_rad)

    # Tính toán tọa độ đích (Target X, Y) trên bản đồ Map bằng cách cộng độ lệch (đổi sang mét) 
    # vào vị trí Odom hiện tại của AGV
    target_x = G_STATE.agv_odom_x + global_dx_mm / 1000.0
    target_y = G_STATE.agv_odom_y + global_dy_mm / 1000.0
    
    # Trả về một mission dạng 'adjust' (điều chỉnh ngắn) gồm điểm xuất phát và đích đến
    return {
        "type": "adjust",
        "path": [[G_STATE.agv_odom_x, G_STATE.agv_odom_y], [target_x, target_y]],
        "final_yaw": G_STATE.agv_odom_yaw, # Giữ nguyên góc hướng hiện tại, xe chỉ tịnh tiến tiến/lùi
    }


def main_vision():
    threading.Thread(target=start_async_servers, daemon=True).start()

    camera_matrix = np.load(CAMERA_MATRIX_FILE)
    dist_coeffs = np.load(DIST_COEFFS_FILE)
    detector = create_aruco_detector(ARUCO_DICT)

    camera = CameraPi(
        kich_thuoc=(FRAME_WIDTH, FRAME_HEIGHT),
        frame_rate=FRAME_RATE,
        rotation=FRAME_ROTATION,
    )

    tcp_arm = TCPCommandServer(
        host=PI_HOST,
        port=PI_ARM_PORT,
        response_timeout=TCP_RESPONSE_TIMEOUT_SEC,
    )
    tcp_arm.start()

    smooth_pose_by_id = {}
    latest_target = None
    last_stage_log = None
    last_adjust_time = 0.0
    marker_not_found_start_time = None

    print("ESC = quit")
    print("Pi4 MASTER: GUI WebSocket + AGV USB Serial + ARM TCP + Camera ArUco")
    print("ARM command: P/D,ID,x_mm,y_mm,z_mm. Khong gui Euler.")

    camera.bat_dau()

    try:
        while True:
            # ------------------------------------------------------------
            # 1) ĐỌC PHẢN HỒI TỪ PICO ARM
            # ------------------------------------------------------------
            if tcp_arm.is_connected():
                msg = tcp_arm.read_message()
                if msg is not None and "DONE" in msg:
                    G_STATE.arm_done = True
                    ws_log("Pico Arm bao DONE.")

            # ------------------------------------------------------------
            # 2) STATE MACHINE ĐIỀU PHỐI TOÀN HỆ
            # ------------------------------------------------------------
            if G_STATE.stage != last_stage_log:
                print("[MASTER STATE]", G_STATE.stage, "ID", G_STATE.target_id)
                ws_log("STATE = {} | ID = {}".format(G_STATE.stage, G_STATE.target_id))
                last_stage_log = G_STATE.stage

            if G_STATE.stop_requested:
                send_stop_to_agv()
                G_STATE.stop_requested = False
                G_STATE.stage = "IDLE"

            if G_STATE.stage == "START_AGV_PICKUP":
                G_STATE.agv_done = False

                # Lan dau cua full_mission moi: reset pose ESP32 ve diem START tren GUI.
                # Sau do cac mission pickup/split/return tiep theo se noi tiep pose that.
                if len(G_STATE.picked_ids) == 0 and not G_STATE.agv_start_reset_sent:
                    ok_reset, info_reset = send_reset_to_agv_from_mission(G_STATE.pick_mission_template, start_yaw_deg=0.0)
                    ws_log("RESET pose AGV ve START GUI: {}".format(info_reset))
                    if ok_reset:
                        try:
                            _mt, _fy, _path = validate_mission_path(G_STATE.pick_mission_template)
                            G_STATE.agv_odom_x = float(_path[0][0])
                            G_STATE.agv_odom_y = float(_path[0][1])
                            G_STATE.agv_odom_yaw = 0.0
                        except Exception:
                            pass
                        G_STATE.agv_start_reset_sent = True
                    else:
                        G_STATE.stage = "IDLE"
                        continue

                ok, info = send_mission_to_agv(G_STATE.pick_mission_template)
                ws_log("Gui AGV pickup ID {}: {}".format(G_STATE.target_id, info))
                G_STATE.stage = "WAIT_AGV_PICKUP" if ok else "IDLE"

            elif G_STATE.stage == "WAIT_AGV_PICKUP" and G_STATE.agv_done:
                G_STATE.agv_done = False
                G_STATE.target_id = None
                G_STATE.stage = "SCANNING_TARGET"
                marker_not_found_start_time = time.time()
                ws_log("Da den diem gap, bat dau quet tim vat the (toi da 10s)...")

            elif G_STATE.stage == "SEND_ARM_PICK":
                if G_STATE.arm_target_pose is not None:
                    G_STATE.arm_done = False
                    x, y, z = G_STATE.arm_target_pose
                    ok, info = tcp_arm.send_cmd("P", G_STATE.target_id, x, y, z)
                    ws_log("Gui ARM pickup P,{},{:.1f},{:.1f},{:.1f}: {}".format(G_STATE.target_id, x, y, z, info))
                    if ok:
                        G_STATE.stage = "WAIT_ARM_PICK"
                    else:
                        G_STATE.stage = "ADJUST_OR_PICK"

            elif G_STATE.stage == "WAIT_ARM_PICK" and G_STATE.arm_done:
                G_STATE.arm_done = False
                G_STATE.stage = "START_AGV_SPLIT"

            elif G_STATE.stage == "START_AGV_SPLIT":
                G_STATE.agv_done = False
                split_mission = mission_with_current_start(G_STATE.split_mission_template)
                ok, info = send_mission_to_agv(split_mission)
                ws_log("Gui AGV split ID {}: {}".format(G_STATE.target_id, info))
                G_STATE.stage = "WAIT_AGV_SPLIT" if ok else "IDLE"

            elif G_STATE.stage == "WAIT_AGV_SPLIT" and G_STATE.agv_done:
                G_STATE.agv_done = False
                G_STATE.stage = "SEND_ARM_DROP"

            elif G_STATE.stage == "SEND_ARM_DROP":
                G_STATE.arm_done = False
                dx, dy, dz = DROP_POSITIONS_BY_ID.get(G_STATE.target_id, (260.0, 0.0, 70.0))
                ok, info = tcp_arm.send_cmd("D", G_STATE.target_id, dx, dy, dz)
                ws_log("Gui ARM drop D,{},{:.1f},{:.1f},{:.1f}: {}".format(G_STATE.target_id, dx, dy, dz, info))
                G_STATE.stage = "WAIT_ARM_DROP" if ok else "IDLE"

            elif G_STATE.stage == "WAIT_ARM_DROP" and G_STATE.arm_done:
                G_STATE.arm_done = False
                if G_STATE.target_id is not None and G_STATE.target_id not in G_STATE.picked_ids:
                    G_STATE.picked_ids.append(G_STATE.target_id)
                G_STATE.stage = "START_AGV_RETURN"

            elif G_STATE.stage == "START_AGV_RETURN":
                G_STATE.agv_done = False
                return_mission = mission_with_current_start(G_STATE.return_mission_template)
                ok, info = send_mission_to_agv(return_mission)
                ws_log("Gui AGV return ID {}: {}".format(G_STATE.target_id, info))
                G_STATE.stage = "WAIT_AGV_RETURN" if ok else "IDLE"

            elif G_STATE.stage == "WAIT_AGV_RETURN" and G_STATE.agv_done:
                G_STATE.agv_done = False
                if getattr(G_STATE, 'no_more_objects', False) or getattr(G_STATE, 'no_more_objects_after_this', False) or len(G_STATE.picked_ids) >= 3:
                    G_STATE.stage = "DONE_ALL"
                    ws_log("Hoan tat nhiem vu, xe da quay ve va dung im.")
                else:
                    G_STATE.stage = "START_AGV_PICKUP"

            elif G_STATE.stage == "WAIT_AGV_ADJUST" and G_STATE.agv_done:
                G_STATE.agv_done = False
                G_STATE.stage = "ADJUST_OR_PICK"

            # ------------------------------------------------------------
            # 3) CAMERA + ARUCO
            # ------------------------------------------------------------
            frame_rgb = camera.doc_khung_hinh()
            corners, ids, _ = detector.detectMarkers(frame_rgb)
            frame_bgr = cv2.cvtColor(frame_rgb, cv2.COLOR_RGB2BGR)
            latest_target = None
            visible_targets = []

            if ids is not None and len(ids) > 0:
                ids_flat = ids.flatten()
                cv2.aruco.drawDetectedMarkers(frame_bgr, corners, ids_flat.reshape(-1, 1))

                for i, marker_id in enumerate(ids_flat):
                    marker_id = int(marker_id)
                    if marker_id not in TARGET_IDS_PRIORITY:
                        continue

                    success, rvec, tvec = estimate_pose_single_marker(
                        corners[i], MARKER_LENGTH, camera_matrix, dist_coeffs
                    )
                    if not success:
                        continue

                    robot_x, robot_y, robot_z, dbg = marker_pose_to_robot(rvec, tvec)
                    raw_pose3 = np.array([robot_x, robot_y, robot_z], dtype=float)

                    prev_pose = smooth_pose_by_id.get(marker_id)
                    pose_smooth = ema_update(prev_pose, raw_pose3, SMOOTH_ALPHA)
                    smooth_pose_by_id[marker_id] = pose_smooth
                    G_STATE.latest_marker_pose_by_id[marker_id] = pose_smooth

                    inside = is_inside_workspace(pose_smooth[0], pose_smooth[1], pose_smooth[2])
                    dist_xy = math.sqrt(float(pose_smooth[0]) ** 2 + float(pose_smooth[1]) ** 2)

                    if SHOW_AXES:
                        cv2.drawFrameAxes(
                            frame_bgr,
                            camera_matrix,
                            dist_coeffs,
                            rvec,
                            tvec,
                            MARKER_LENGTH * 0.5,
                        )

                    pts = np.array(corners[i], dtype=np.int32).reshape(4, 2)
                    x_min = int(np.min(pts[:, 0]))
                    y_min = int(np.min(pts[:, 1]))
                    status_line = "OK" if inside else "OUTSIDE_LIMIT"
                    draw_text(
                        frame_bgr,
                        [
                            "ID {} {}".format(marker_id, status_line),
                            "ROBOT X={:.0f} Y={:.0f} Z={:.0f} mm".format(
                                pose_smooth[0], pose_smooth[1], pose_smooth[2]
                            ),
                            "DIST={:.0f} mm".format(dist_xy),
                        ],
                        x_min,
                        max(20, y_min - 75),
                        (0, 255, 255) if inside else (0, 0, 255),
                    )

                    # Cho phép AGV ngắm và tiến tới cả những vật ở xa ngoài tầm với (OUTSIDE_LIMIT)
                    visible_targets.append((marker_id, pose_smooth, inside, dist_xy))

                    if marker_id == G_STATE.target_id:
                        latest_target = (marker_id, pose_smooth, inside, dist_xy)

            if G_STATE.stage == "SCANNING_TARGET":
                valid_targets = [t for t in visible_targets if t[0] in TARGET_IDS_PRIORITY and t[0] not in G_STATE.picked_ids]
                if valid_targets:
                    best_target = min(valid_targets, key=lambda x: x[0])
                    G_STATE.target_id = best_target[0]
                    ws_log("Da chon muc tieu ID {} de gap.".format(G_STATE.target_id))
                    
                    if len(valid_targets) == 1:
                        G_STATE.no_more_objects_after_this = True
                    else:
                        G_STATE.no_more_objects_after_this = False

                    G_STATE.stage = "ADJUST_OR_PICK"
                    marker_not_found_start_time = None
                else:   
                    if marker_not_found_start_time is None:
                        marker_not_found_start_time = time.time()
                    elif time.time() - marker_not_found_start_time > 10.0:
                        ws_log("Khong tim thay vat the nao sau 10s, xe quay ve!")
                        marker_not_found_start_time = None
                        G_STATE.no_more_objects = True
                        G_STATE.stage = "START_AGV_RETURN"

            elif G_STATE.stage == "ADJUST_OR_PICK":
                if latest_target is not None:
                    marker_not_found_start_time = None
                    marker_id, pose_smooth, inside, dist_xy = latest_target
                    if inside and PICK_DISTANCE_MIN_MM <= dist_xy <= PICK_DISTANCE_MAX_MM:
                        G_STATE.arm_target_pose = np.array(pose_smooth, dtype=float)
                        G_STATE.arm_target_pose[2] = 70.0
                        G_STATE.last_pick_pose_by_id[marker_id] = G_STATE.arm_target_pose
                        G_STATE.stage = "SEND_ARM_PICK"
                    elif not (PICK_DISTANCE_MIN_MM <= dist_xy <= PICK_DISTANCE_MAX_MM):
                        now = time.time()
                        if now - last_adjust_time > 1.0:
                            adjust_mission = make_adjust_mission(pose_smooth)
                            if adjust_mission is not None:
                                G_STATE.agv_done = False
                                ok, info = send_mission_to_agv(adjust_mission)
                                ws_log("Can chinh AGV vi khoang cach {:.1f} mm: {}".format(dist_xy, info))
                                if ok:
                                    last_adjust_time = now
                                    G_STATE.stage = "WAIT_AGV_ADJUST"
                    else:
                        ws_log("Vat ID {} da dat cu ly nhung OUTSIDE_LIMIT (Z hoac Y vuot chuan). Bo qua!".format(marker_id))
                        G_STATE.picked_ids.append(marker_id)
                        G_STATE.target_id = None
                        G_STATE.stage = "SCANNING_TARGET"
                else:
                    if marker_not_found_start_time is None:
                        marker_not_found_start_time = time.time()
                    elif time.time() - marker_not_found_start_time > 10.0:
                        ws_log("Khong tim thay marker ID {} qua 10s, xe quay ve!".format(G_STATE.target_id))
                        marker_not_found_start_time = None
                        G_STATE.no_more_objects = True
                        G_STATE.stage = "START_AGV_RETURN"
            elif G_STATE.stage == "WAIT_AGV_ADJUST":
                if latest_target is not None:
                    marker_not_found_start_time = None
                else:
                    if marker_not_found_start_time is None:
                        marker_not_found_start_time = time.time()
                    elif time.time() - marker_not_found_start_time > 5.0:
                        ws_log("Khong tim thay marker ID {} qua 5s, xe tu quay ve!".format(G_STATE.target_id))
                        marker_not_found_start_time = None
                        G_STATE.no_more_objects = True
                        G_STATE.stage = "START_AGV_RETURN"
            elif G_STATE.stage not in ("SCANNING_TARGET", "ADJUST_OR_PICK", "WAIT_AGV_ADJUST"):
                marker_not_found_start_time = None

            # ------------------------------------------------------------
            # 4) HIỂN THỊ DEBUG
            # ------------------------------------------------------------
            arm_status = "ARM: CONNECTED" if tcp_arm.is_connected() else "ARM: WAITING PICO"
            agv_status = "AGV: CONNECTED" if AGV_SERVER.connected else "AGV: WAITING ESP32"
            cv2.putText(
                frame_bgr,
                "{} | {}".format(agv_status, arm_status),
                (20, 30),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.62,
                (0, 255, 0),
                2,
            )
            cv2.putText(
                frame_bgr,
                "STATE: {} | ID: {} | ODOM x={:.2f} y={:.2f} yaw={:.1f}".format(
                    G_STATE.stage,
                    G_STATE.target_id,
                    G_STATE.agv_odom_x,
                    G_STATE.agv_odom_y,
                    G_STATE.agv_odom_yaw,
                ),
                (20, 58),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.52,
                (255, 255, 255),
                2,
            )
            cv2.putText(
                frame_bgr,
                "ESC: quit | ARM command P/D,ID,x,y,z | no Euler",
                (20, 86),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.50,
                (255, 255, 255),
                1,
            )

            cv2.imshow(WINDOW_NAME, frame_bgr)
            key = cv2.waitKey(1) & 0xFF
            if key == 27:
                break

    finally:
        camera.dung()
        tcp_arm.stop()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main_vision()


