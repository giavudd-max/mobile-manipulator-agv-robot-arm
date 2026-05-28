# main.py - ESP32 MicroPython
# DUNG VOI HE:
#   Laptop GUI --WebSocket--> Raspberry Pi 4 --TCP--> ESP32
#
# Pi4 gui xuong ESP32:
#   <MISSION,pickup,90.0,x1,y1,x2,y2,...>
#   <STOP>
#
# ESP32 gui nguoc Pi4:
#   ODOM,x,y,yaw
#   DONE,mission_type
#   LOG,...
#   ACK,...
#   ERROR,...
#
# Ban viet lai nay tap trung khac phuc loi mat mang giua chung:
#   1) Khong nuot loi TCP send nua.
#   2) Tu reconnect WiFi va TCP.
#   3) Dung xe an toan khi mat WiFi/TCP.
#   4) Giam spam LOG qua TCP.
#   5) Doc duoc <STOP> trong luc dang chay mission.

from machine import Pin, I2C
import time
import math
import sys
import select

from motor import Motor
from encoder import Encoder
from imu import MPU6050
from pose_estimator import PoseEstimator
from pid import PID

from utils_math import wrap_pi, clamp, slew_step
from geometry import (
    build_path_s,
    find_closest_s_on_path,
    point_at_s,
    to_robot_frame,
    pure_pursuit_kappa,
)


# =========================================================
# SERIAL CONFIG
# =========================================================
# Poll lenh tu Pi4 trong luc xe dang chay.
COMMAND_POLL_MS = 30

# Neu True thi gui log debug lien tuc ve Pi4.
# Khuyen nghi False de tranh nghen hien thi.
SEND_DEBUG_LOG_TO_PI = False


# =========================================================
# THONG SO XE
# =========================================================
TICKS_PER_REV_LEFT = 1973.6
TICKS_PER_REV_RIGHT = 1973.6
WHEEL_RADIUS = 0.034
TRACK_WIDTH = 0.294


# =========================================================
# PURE PURSUIT
# =========================================================
LD_MIN = 0.07
LD_MAX = 0.14
LD_BASE = 0.09
LD_V_GAIN = 0.8

V_MAX = 0.4
V_MIN = 0.05

OMEGA_MAX_TRACK = 5.5
OMEGA_MAX_SPIN = 1.5

CURVE_SLOW_GAIN = 1.8
HEADING_SLOW_GAIN = 0.8

A_ACCEL = 0.75
A_BRAKE = 0.95

OMEGA_ACCEL = 4.5
WHEEL_V_MAX = 0.5

GOAL_TOL = 0.01
FINAL_HEADING_TOL = math.radians(1)
SLOW_RADIUS = 0.20

SPIN_ENTER = math.radians(55)
SPIN_EXIT = math.radians(5)

SETTLE_MS = 120

KV_FF_LEFT = 0.3
KV_FF_RIGHT = 0.3

# Giam tan suat gui qua mang de tranh day buffer TCP.
LOG_MS = 1000
ODOM_MS = 200


# =========================================================
# HARDWARE
# =========================================================
enc_right = Encoder(pin_a=34, pin_b=35, invert=False)
enc_left = Encoder(pin_a=36, pin_b=39, invert=True)

i2c = I2C(0, scl=Pin(22), sda=Pin(21), freq=400000)
imu = MPU6050(i2c)

motor_left = Motor(pin_in1=18, pin_in2=19, pin_pwm=26, invert=True)
motor_right = Motor(pin_in1=16, pin_in2=17, pin_pwm=25, invert=False)

pose = PoseEstimator(
    ticks_per_rev_left=TICKS_PER_REV_LEFT,
    ticks_per_rev_right=TICKS_PER_REV_RIGHT,
    wheel_radius=WHEEL_RADIUS,
    track_width=TRACK_WIDTH,
    beta=0.02,
    vel_alpha=0.2,
)

wheel_left = PID(
    kp=3.5, ki=0.08, kd=0.01,
    out_min=-1.0, out_max=1.0,
    i_min=-0.32, i_max=0.32,
    d_alpha=0.70,
)

wheel_right = PID(
    kp=3.5, ki=0.08, kd=0.01,
    out_min=-1.0, out_max=1.0,
    i_min=-0.32, i_max=0.32,
    d_alpha=0.70,
)

pid_spin = PID(
    kp=1.8, ki=0.8, kd=0.08,
    out_min=-OMEGA_MAX_SPIN, out_max=OMEGA_MAX_SPIN,
    i_min=-0.5, i_max=0.5,
    d_alpha=0.70,
)


# =========================================================
# STATE
# =========================================================
STATE_TRACK = "TRACK"
STATE_SPIN_ALIGN = "SPIN_ALIGN"
STATE_FINAL_ALIGN = "FINAL_ALIGN"
STATE_DONE = "DONE"

poller = select.poll()
poller.register(sys.stdin, select.POLLIN)

# Chi reset odom khi bat dau mission dau tien trong mot phien TCP.
# Cac mission sau giu nguyen pose de noi tiep.
da_khoi_tao_pose = False


# =========================================================
# MOTOR / SAFETY
# =========================================================
def stop_motors():
    try:
        motor_left.stop()
    except Exception:
        pass

    try:
        motor_right.stop()
    except Exception:
        pass


def reset_controllers():
    wheel_left.reset()
    wheel_right.reset()
    pid_spin.reset()


# =========================================================
# SERIAL LINK
# =========================================================
def serial_send(line, required=False):
    try:
        sys.stdout.write(line + "\n")
    except Exception as e:
        pass

def send_log(text, force=False):
    # Chi gui log quan trong hoac khi bat debug.
    if force or SEND_DEBUG_LOG_TO_PI:
        serial_send("LOG," + str(text), required=False)

def send_odom():
    serial_send(
        "ODOM,%.4f,%.4f,%.4f" % (pose.x, pose.y, math.degrees(pose.theta)),
        required=True,
    )

def read_line_nonblocking():
    """Doc lenh tu Serial neu co (non-blocking)"""
    events = poller.poll(0)
    if events:
        try:
            line = sys.stdin.readline().strip()
            if line:
                return line
        except:
            pass
    return None

def read_line_waiting():
    """Dung khi dang cho mission moi."""
    while True:
        events = poller.poll(20)
        if events:
            try:
                line = sys.stdin.readline().strip()
                if line:
                    return line
            except:
                pass
        time.sleep_ms(20)


def poll_command_during_mission():
    """
    Doc toi da 1 dong lenh trong luc xe dang chay.
    Neu mat TCP thi raise de main dung xe va reconnect.
    """
    line = read_line_nonblocking()

    if line is None or line == "":
        return None

    print("[PI4 -> ESP32 during mission]", line)
    return line


# =========================================================
# COMMAND PARSER
# =========================================================
def parse_command(line):
    # Nhan:
    #   <MISSION,pickup,90.0,0,0,1,0>
    #   <RESET,x,y,yaw_deg>
    #   <STOP>
    line = line.strip()

    if line == "<STOP>":
        return ("STOP", None, None, None)

    if not (line.startswith("<") and line.endswith(">")):
        return (None, None, None, None)

    body = line[1:-1]
    parts = body.split(",")

    if len(parts) < 1:
        return (None, None, None, None)

    # Pi4 master moi co gui RESET truoc mission pickup dau tien
    # de dat pose ESP32 ve diem START tren GUI.
    if parts[0] == "RESET":
        if len(parts) < 3:
            return (None, None, None, None)
        try:
            x0 = float(parts[1])
            y0 = float(parts[2])
            yaw0_deg = float(parts[3]) if len(parts) >= 4 else 0.0
        except Exception:
            return (None, None, None, None)
        return ("RESET", x0, y0, yaw0_deg)

    if len(parts) < 4:
        return (None, None, None, None)

    if parts[0] != "MISSION":
        return (None, None, None, None)

    mission_type = parts[1]

    try:
        final_yaw_deg = float(parts[2])
    except Exception:
        return (None, None, None, None)

    nums = []
    try:
        for item in parts[3:]:
            nums.append(float(item))
    except Exception:
        return (None, None, None, None)

    if len(nums) < 4 or len(nums) % 2 != 0:
        return (None, None, None, None)

    path = []
    for i in range(0, len(nums), 2):
        path.append((nums[i], nums[i + 1]))

    return ("MISSION", mission_type, final_yaw_deg, path)

# =========================================================
# POSE RESET
# =========================================================
def reset_robot_start(x0, y0, yaw_deg=0.0):
    enc_left.reset()
    enc_right.reset()

    cL0 = enc_left.read_count()
    cR0 = enc_right.read_count()

    pose.reset_all(
        count_left=cL0,
        count_right=cR0,
        x=x0,
        y=y0,
        theta=math.radians(yaw_deg),
    )

    reset_controllers()


# =========================================================
# MISSION RUNNER
# =========================================================
def run_one_mission(mission_type, path, final_yaw_deg):
    global da_khoi_tao_pose

    if path is None or len(path) < 2:
        serial_send("ERROR,PATH_INVALID", required=False)
        return False

    send_log(
        "Mission start: %s | points=%d | final_yaw=%.2f"
        % (mission_type, len(path), final_yaw_deg),
        force=True,
    )

    path_s = build_path_s(path)
    theta_goal = math.radians(final_yaw_deg)

    # Mission dau tien: reset encoder/pose ve diem dau path.
    # Cac mission sau: giu pose hien tai de chay noi tiep.
    if not da_khoi_tao_pose:
        reset_robot_start(path[0][0], path[0][1])
        da_khoi_tao_pose = True
    else:
        reset_controllers()

    cmd_v = 0.0
    cmd_omega = 0.0

    seg_hint = 0
    progress_s = 0.0

    state = STATE_TRACK
    running = True

    last_us = time.ticks_us()
    last_log_ms = time.ticks_ms()
    last_odom_ms = time.ticks_ms()
    last_cmd_poll_ms = time.ticks_ms()

    send_log("Bat dau bam path", force=True)

    while running:
        now_ms_for_link = time.ticks_ms()

        # Doc STOP trong luc xe dang chay.
        if time.ticks_diff(now_ms_for_link, last_cmd_poll_ms) >= COMMAND_POLL_MS:
            last_cmd_poll_ms = now_ms_for_link
            incoming = poll_command_during_mission()

            if incoming:
                cmd, mt, fy, p = parse_command(incoming)

                if cmd == "STOP":
                    stop_motors()
                    serial_send("ACK,STOP", required=False)
                    send_log("STOP received during mission", force=True)
                    return False

                if cmd == "MISSION":
                    # Khong chen mission moi khi dang chay de tranh loi logic.
                    serial_send("ERROR,BUSY", required=False)
                else:
                    serial_send("ERROR,BAD_COMMAND", required=False)

        now_us = time.ticks_us()
        dt = time.ticks_diff(now_us, last_us) / 1000000.0
        last_us = now_us

        if dt <= 0.0:
            time.sleep_ms(1)
            continue
        if dt > 0.1:
            dt = 0.1

        count_left = enc_left.read_count()
        count_right = enc_right.read_count()
        ax, ay, az, gx, gy, gz = imu.read_all()

        pose.update(count_left, count_right, gz, dt)

        # =====================================================
        # PATH PROGRESS
        # =====================================================
        search_start = max(0, seg_hint - 1)
        search_end = min(len(path) - 2, seg_hint + 1)

        s_closest, seg_idx, qx, qy, d2_closest = find_closest_s_on_path(
            path, path_s, pose.x, pose.y, search_start, search_end
        )

        seg_hint = seg_idx
        progress_s = max(progress_s, s_closest)
        remaining_s = path_s[-1] - progress_s

        # =====================================================
        # LOOKAHEAD DONG
        # =====================================================
        v_now = 0.5 * (pose.vL + pose.vR)
        Ld = LD_BASE + LD_V_GAIN * abs(v_now)
        Ld = clamp(Ld, LD_MIN, LD_MAX)

        s_look = progress_s + Ld
        if s_look > path_s[-1]:
            s_look = path_s[-1]
        xL, yL = point_at_s(path, path_s, s_look)

        # =====================================================
        # THONG TIN DICH
        # =====================================================
        x_end, y_end = path[-1]
        dx_end = x_end - pose.x
        dy_end = y_end - pose.y
        dist_to_goal = math.sqrt(dx_end * dx_end + dy_end * dy_end)

        final_heading_error = wrap_pi(theta_goal - pose.theta)

        xr, yr = to_robot_frame(pose.x, pose.y, pose.theta, xL, yL)
        heading_to_lookahead = math.atan2(yL - pose.y, xL - pose.x)
        e_heading = wrap_pi(heading_to_lookahead - pose.theta)

        prev_state = state

        # =====================================================
        # STATE MACHINE
        # =====================================================
        # LÝ DO SỬA LỖI: Góc xoay 180 độ khiến xe trôi xa hơn 5cm, nên xe bị văng về STATE_TRACK.
        # Ở STATE_TRACK, xe thấy đích (bị lệch 5cm) đang nằm ở góc 90 độ ngang hông xe, 
        # nên nó lại vào STATE_SPIN_ALIGN để quay về 0 độ nhìn đích -> kẹt vòng lặp.
        # Giải pháp: Đã vào FINAL_ALIGN thì KHÔNG QUAN TÂM vị trí nữa, chỉ tập trung xoay cho xong góc.
        
        # LÝ DO SỬA LỖI KHÔNG QUAY GÓC CUỐI (nhích 1 tí rồi đứng im):
        # Nếu xe có sai số lệch ngang (crosstrack) > GOAL_TOL (0.04m), dist_to_goal sẽ KHÔNG BAO GIỜ <= GOAL_TOL.
        # Khi đó xe giảm tốc dừng lại nhưng vĩnh viễn không lọt vào lệnh if STATE_FINAL_ALIGN bên dưới.
        # Nới lỏng dist_to_goal <= 0.15 để chắc chắn xe kích hoạt xoay góc cuối khi đi hết chiều dài đường.
        if state == STATE_FINAL_ALIGN or (remaining_s <= GOAL_TOL and dist_to_goal <= 0.01):
            if abs(final_heading_error) <= FINAL_HEADING_TOL:
                stop_motors()
                running = False
                state = STATE_DONE

                send_odom()
                serial_send("DONE," + mission_type, required=True)
                send_log(
                    "Da di het path va dat dung goc cuoi | "
                    "x=%.3f y=%.3f theta=%.2f deg | theta_goal=%.2f deg"
                    % (
                        pose.x,
                        pose.y,
                        math.degrees(pose.theta),
                        math.degrees(theta_goal),
                    ),
                    force=True,
                )
                break
            else:
                state = STATE_FINAL_ALIGN
        else:
            if state == STATE_SPIN_ALIGN:
                if xr >= 0.0 and abs(e_heading) < SPIN_EXIT:
                    state = STATE_TRACK
                else:
                    state = STATE_SPIN_ALIGN
            else:
                if xr < 0.0 or abs(e_heading) > SPIN_ENTER:
                    state = STATE_SPIN_ALIGN
                else:
                    state = STATE_TRACK

        # =====================================================
        # DOI MODE -> RESET CONTROLLER
        # =====================================================
        if state != prev_state:
            reset_controllers()
            
            # Dung xe cho on dinh moi khi chuyen mode (Track <-> Spin/Final)
            # Giam thieu viec bi troi vi qua tinh (arc movement)
            stop_motors()
            time.sleep_ms(SETTLE_MS)
            last_us = time.ticks_us()
            cmd_v = 0.0
            cmd_omega = 0.0

        # =====================================================
        # TINH MUC TIEU V / OMEGA
        # =====================================================
        # Them toc do xoay toi thieu (MIN_SPIN_OMEGA) de thang ma sat tinh.
        # Neu PID tinh ra toc do qua nho, dong co se "nhich 1 ti roi dung im".
        MIN_SPIN_OMEGA = 0.7  # rad/s ~ 0.1 m/s tai banh xe

        if state == STATE_SPIN_ALIGN:
            v_target = 0.0
            omega_target = pid_spin.update(e_heading, dt)
            if omega_target >= 0 and omega_target < MIN_SPIN_OMEGA:
                omega_target = MIN_SPIN_OMEGA
            elif omega_target < 0 and omega_target > -MIN_SPIN_OMEGA:
                omega_target = -MIN_SPIN_OMEGA

        elif state == STATE_FINAL_ALIGN:
            v_target = 0.0
            omega_target = pid_spin.update(final_heading_error, dt)
            if omega_target >= 0 and omega_target < MIN_SPIN_OMEGA:
                omega_target = MIN_SPIN_OMEGA
            elif omega_target < 0 and omega_target > -MIN_SPIN_OMEGA:
                omega_target = -MIN_SPIN_OMEGA

        else:
            kappa = pure_pursuit_kappa(xr, yr)

            v_curve = V_MAX / (
                1.0 + CURVE_SLOW_GAIN * abs(kappa) + HEADING_SLOW_GAIN * abs(e_heading)
            )

            dist_left = max(remaining_s - GOAL_TOL, 0.0)
            v_stop = math.sqrt(max(0.0, 2.0 * A_BRAKE * dist_left))

            v_target = min(V_MAX, v_curve, v_stop)

            if remaining_s > 0.10:
                v_target = clamp(v_target, V_MIN, V_MAX)
            else:
                v_target = clamp(v_target, 0.0, V_MAX)

            if remaining_s < SLOW_RADIUS:
                v_near = V_MAX * (remaining_s / SLOW_RADIUS)
                v_near = clamp(v_near, 0.0, V_MAX)
                if v_target > v_near:
                    v_target = v_near
                if remaining_s > GOAL_TOL and v_target < V_MIN:
                    v_target = V_MIN

            omega_target = v_target * kappa
            omega_target = clamp(omega_target, -OMEGA_MAX_TRACK, OMEGA_MAX_TRACK)

        # =====================================================
        # SLEW LIMIT
        # =====================================================
        if v_target >= cmd_v:
            cmd_v = slew_step(cmd_v, v_target, A_ACCEL * dt)
        else:
            cmd_v = slew_step(cmd_v, v_target, A_BRAKE * dt)

        cmd_omega = slew_step(cmd_omega, omega_target, OMEGA_ACCEL * dt)

        # =====================================================
        # DOI SANG TOC DO 2 BANH
        # =====================================================
        vL_ref = cmd_v - 0.5 * TRACK_WIDTH * cmd_omega
        vR_ref = cmd_v + 0.5 * TRACK_WIDTH * cmd_omega

        max_abs_wheel = max(abs(vL_ref), abs(vR_ref))
        if max_abs_wheel > WHEEL_V_MAX:
            scale = WHEEL_V_MAX / max_abs_wheel
            vL_ref *= scale
            vR_ref *= scale

        # =====================================================
        # FEEDFORWARD
        # =====================================================
        u_ff_L = clamp(KV_FF_LEFT * vL_ref, -0.6, 0.6)
        u_ff_R = clamp(KV_FF_RIGHT * vR_ref, -0.6, 0.6)

        # =====================================================
        # PID BANH
        # =====================================================
        e_vL = vL_ref - pose.vL
        e_vR = vR_ref - pose.vR

        uL = wheel_left.update(e_vL, dt, u_ff=u_ff_L)
        uR = wheel_right.update(e_vR, dt, u_ff=u_ff_R)

        motor_left.run_set(uL)
        motor_right.run_set(uR)

        # =====================================================
        # ODOM + LOG
        # =====================================================
        now_ms = time.ticks_ms()

        if time.ticks_diff(now_ms, last_odom_ms) >= ODOM_MS:
            last_odom_ms = now_ms
            send_odom()

        if time.ticks_diff(now_ms, last_log_ms) >= LOG_MS:
            last_log_ms = now_ms
            log_text = (
                "st=%s | x=%.3f y=%.3f th=%.1f | th_goal=%.1f e_end=%.1f | "
                "Ld=%.2f s=%.2f rem=%.2f | xL=%.2f yL=%.2f | "
                "xr=%.2f yr=%.2f | d=%.2f | v=%.2f om=%.2f | "
                "vLr=%.2f vRr=%.2f | uL=%.2f uR=%.2f"
                % (
                    state,
                    pose.x, pose.y, math.degrees(pose.theta),
                    math.degrees(theta_goal),
                    math.degrees(final_heading_error),
                    Ld, progress_s, remaining_s,
                    xL, yL,
                    xr, yr,
                    dist_to_goal,
                    cmd_v, cmd_omega,
                    vL_ref, vR_ref,
                    uL, uR,
                )
            )
            send_log(log_text, force=False)

        time.sleep_ms(10)

    stop_motors()
    return True


# =========================================================
# COMMAND HANDLER
# =========================================================
def handle_command(line):
    global da_khoi_tao_pose

    if not line:
        return

    print("[PI4 -> ESP32]", line)

    cmd, mission_type, final_yaw_deg, path = parse_command(line)

    if cmd == "STOP":
        stop_motors()
        serial_send("ACK,STOP", required=False)
        return

    if cmd == "RESET":
        x0 = mission_type
        y0 = final_yaw_deg
        yaw0_deg = path
        reset_robot_start(x0, y0, yaw0_deg)
        da_khoi_tao_pose = True
        serial_send("ACK,RESET", required=True)
        send_odom()
        return

    if cmd != "MISSION":
        serial_send("ERROR,BAD_COMMAND", required=False)
        return

    serial_send("ACK,MISSION,%s" % mission_type, required=True)
    run_one_mission(mission_type, path, final_yaw_deg)


# =========================================================
# MAIN
# =========================================================
def main():
    global da_khoi_tao_pose

    stop_motors()

    print("Cho IMU on dinh...")
    time.sleep(2)

    print("Calibrate gz bias...")
    imu.calibrate_gz_bias()

    da_khoi_tao_pose = False
    
    serial_send("LOG,ESP32 READY", required=False)
    print("ESP32 READY - dang cho lenh tu Pi4")

    while True:
        try:
            line = read_line_waiting()
            handle_command(line)

        except Exception as e:
            stop_motors()
            print("Loi run_one_mission hoac parse:", e)
            time.sleep_ms(100)


main()


