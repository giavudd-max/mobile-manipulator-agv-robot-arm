import utime
import math
import network
import socket
from machine import Pin, PWM

# =========================================================
# CONFIG KET NOI PI4
# =========================================================
WIFI_SSID = ""
WIFI_PASS = ""
PI_IP = ""
PI_PORT = 5000

# =========================================================
# THONG SO CO KHI / GIOI HAN
# =========================================================
L1, L2, L3, L4 = 181.65, 120.0, 120.0, 110.0
J1_MIN, J1_MAX = -180.0, 95.0
J2_MIN, J2_MAX = -120.0, 47.0
J3_MIN, J3_MAX = -90.0, 25.0
J23_DIFF_MAX = 95.0
Z_MIN_SAFE, Z_SAFE_TOL = 50.0, 0.5

# Gioi han mem toa do lenh tu Pi4.
PICO_X_MAX_MM = 330.0
PICO_X_TOL_MM = 5.0

# Sai so cho phep cho mo hinh IK.
IK_REACH_TOL_MM = 15.0
IK_EDGE_EPS_MM = 0.1

SERVO_GRIPPER_PIN = 8

# =========================================================
# HOME / CHU TRINH AN TOAN
# =========================================================
HOME_J1 = 0.0
HOME_J2 = 0.0
HOME_J3 = 0.0 
HOME_TOL_DEG = 1.0

# Sau khi kep/tha, nang dau gap len cao truoc khi ve HOME.
Z_LIFT_SAFE = 130.0

# Bat buoc ve HOME thanh cong moi gui DONE cho Pi4.
REQUIRE_HOME_BEFORE_DONE = True

# Test servo khi khoi dong: CLOSE -> OPEN -> AUTO_HOME.
TEST_GRIPPER_AT_STARTUP = True
GRIPPER_TEST_WAIT_MS = 500

# Pi4 master hien tai chi can nhan DONE tu Pico.
# Van gui LOG de debug serial/TCP, nhung TUYET DOI khong ghi chu "DONE" trong LOG,
# vi master_pi4.py dang check substring: if "DONE" in msg.
SEND_STATUS_TO_PI = True

ARM_BUSY = False

# =========================================================
# SUA DIEU KIEN CHAY BINH THUONG
# =========================================================
# Cong tac hanh trinh chi dung de AUTO_HOME.
# Khi dang gap/tha/ve HOME, neu van chan limit switch o chieu duong
# thi J2/J3 se khong nang len duoc tu goc am ve goc 0.
USE_LIMIT_SWITCH_IN_NORMAL_MOVE = False

# Tang timeout mot chut de tranh motor cham/nang tai bi bao fail som.
MOTION_TIMEOUT_FACTOR = 4.0
MOTION_TIMEOUT_EXTRA_US = 1000000


# =========================================================
# HAM GUI LOG / RESPONSE
# =========================================================
def hien_thi_trang_thai(noi_dung, sock=None):
    """In trang thai ra serial Pico, dong thoi gui LOG ve Pi4 de debug."""
    text = "ARM: " + str(noi_dung)
    try:
        print(text)
    except:
        pass

    if sock is not None and SEND_STATUS_TO_PI:
        try:
            sock.sendall(("LOG,{}\n".format(text)).encode("utf-8"))
        except:
            pass


def gui_phan_hoi(sock, text):
    """Gui phan hoi ve Pi4. Chi gui DONE sau khi chu trinh da ve HOME."""
    try:
        if not text.endswith("\n"):
            text += "\n"
        sock.sendall(text.encode("utf-8"))
    except:
        pass


# =========================================================
# KINEMATICS / LIMIT
# =========================================================
def kiem_tra_gioi_han(j1, j2, j3):
    if j1 < J1_MIN or j1 > J1_MAX:
        return False
    if j2 < J2_MIN or j2 > J2_MAX:
        return False
    if j3 < J3_MIN or j3 > J3_MAX:
        return False
    if abs(j3 - j2) > J23_DIFF_MAX:
        return False
    try:
        _, _, z_fk = solve_fk(j1, j2, j3)
        if z_fk < (Z_MIN_SAFE - Z_SAFE_TOL):
            return False
    except:
        pass
    return True


class Joint:
    def __init__(self, pul_pin_num, dir_pin_num, limit_pin_num, step_per_deg, max_v, max_a):
        self.pul_pin = Pin(pul_pin_num, Pin.OUT)
        self.dir_pin = Pin(dir_pin_num, Pin.OUT)
        self.limit_pin = Pin(limit_pin_num, Pin.IN, Pin.PULL_UP)
        self.step_per_deg = float(step_per_deg)
        self.max_v = float(max_v)
        self.max_a = float(max_a)
        self.current_angle = 0.0
        self.target_angle = 0.0
        self.step_error_accum = 0.0
        self.steps_total = 0
        self.steps_done = 0
        self.is_moving = False
        self.dir_sign = 1


class ServoGripper:
    def __init__(self, pin_num):
        self.pwm = PWM(Pin(pin_num))
        self.pwm.freq(50)

    def write_angle(self, angle, wait_ms=300):
        angle = max(0.0, min(180.0, float(angle)))
        pulse_us = 500 + (2500 - 500) * (angle / 180.0)
        self.pwm.duty_u16(int((pulse_us / 20000.0) * 65535.0))
        if wait_ms:
            utime.sleep_ms(int(wait_ms))

    def open(self, wait_ms=300):
        self.write_angle(20.0, wait_ms)

    def close(self, wait_ms=300):
        self.write_angle(175.0, wait_ms)


def calculate_min_time(steps, v_max, accel):
    if steps == 0 or v_max <= 0 or accel <= 0:
        return 0.0
    t_acc_needed = v_max / accel
    s_acc_dec = accel * (t_acc_needed ** 2)
    if s_acc_dec >= steps:
        return 2.0 * math.sqrt(float(steps) / accel)
    return (2.0 * t_acc_needed) + ((steps - s_acc_dec) / v_max)


def plan_sync_motion(joints):
    max_t = 0.0
    for j in joints:
        exact_steps = ((j.target_angle - j.current_angle) * j.step_per_deg) + j.step_error_accum
        steps = int(round(exact_steps))
        j.step_error_accum = exact_steps - float(steps)
        j.steps_total = abs(steps)
        j.dir_pin.value(1 if steps > 0 else 0)
        j.dir_sign = 1 if steps > 0 else -1
        j.steps_done = 0
        if j.steps_total > 0:
            max_t = max(max_t, calculate_min_time(j.steps_total, j.max_v, j.max_a))

    for j in joints:
        S = j.steps_total
        if S == 0 or max_t <= 0:
            j.is_moving = False
            continue
        j.is_moving = True
        j.t_acc = max_t / 4.0
        rem = max_t - j.t_acc
        j.vmax_new = float(S) / rem if rem > 0 else 0.0
        j.accel_new = j.vmax_new / j.t_acc if j.t_acc > 0 else 0.0
    return max_t


def velocity_at_step(j, current_step):
    if j.steps_total == 0:
        return 0.0
    s_acc = 0.5 * j.accel_new * (j.t_acc ** 2)
    v_min = max(20.0, j.vmax_new * 0.05)
    if current_step < s_acc:
        return math.sqrt(2.0 * j.accel_new * current_step) if current_step > 0 else v_min
    elif current_step > (j.steps_total - s_acc):
        s_rem = j.steps_total - current_step
        return math.sqrt(2.0 * j.accel_new * s_rem) if s_rem > 0 else v_min
    return max(v_min, min(j.vmax_new, j.vmax_new))


def execute_motion(joints, duration_s):
    """
    Chay step dong bo.

    SUA LOI QUAN TRONG:
    - Code cu neu TIMEOUT thi van return True neu khong emg_stop.
    - Khi return True sai, Pico co the gui DONE cho Pi4 trong khi tay chua ve HOME.
    - Ban nay chi return True khi tat ca joint thuc su chay du step.
    """
    if duration_s <= 0:
        return True

    timeout_us = int(duration_s * 1000000 * MOTION_TIMEOUT_FACTOR) + MOTION_TIMEOUT_EXTRA_US
    t_start = utime.ticks_us()
    emg_stop = False
    timed_out = False

    for j in joints:
        j.start_angle = j.current_angle
        j.last_step_us = t_start

    while True:
        now = utime.ticks_us()
        all_done = True
        need_delay = False

        for j in joints:
            if not j.is_moving or j.steps_done >= j.steps_total:
                continue

            all_done = False

            # KHONG chan cong tac hanh trinh khi chay binh thuong.
            # Limit switch chi dung trong auto_home().
            # Neu chan o day, J2/J3 se bi dung ngay khi nang len tu goc am ve 0.
            if USE_LIMIT_SWITCH_IN_NORMAL_MOVE:
                if j.limit_pin.value() == 1 and j.dir_sign == 1:
                    emg_stop = True
                    break

            v = velocity_at_step(j, j.steps_done)
            inv_us = max(80, int(1000000.0 / v))
            if j.steps_done == 0 or utime.ticks_diff(now, j.last_step_us) >= inv_us:
                j.pul_pin.value(1)
                j.last_step_us = now if j.steps_done == 0 else utime.ticks_add(j.last_step_us, inv_us)
                j.steps_done += 1
                need_delay = True

        if emg_stop:
            break
        if all_done:
            break
        if utime.ticks_diff(now, t_start) > timeout_us:
            timed_out = True
            break

        if need_delay:
            utime.sleep_us(10)
            for j in joints:
                if j.is_moving:
                    j.pul_pin.value(0)

    # Dam bao chan PUL ve LOW.
    for j in joints:
        try:
            j.pul_pin.value(0)
        except:
            pass

    # Cap nhat goc theo so step da thuc hien.
    for j in joints:
        if j.is_moving:
            j.current_angle = j.start_angle + ((j.steps_done / j.step_per_deg) * j.dir_sign)
        j.is_moving = False

    motion_complete = True
    for j in joints:
        if j.steps_done < j.steps_total:
            motion_complete = False
            break

    return (not emg_stop) and (not timed_out) and motion_complete


def solve_ik(x, y, z):
    if z < (Z_MIN_SAFE - Z_SAFE_TOL):
        return None

    if x > (PICO_X_MAX_MM + PICO_X_TOL_MM):
        return None

    q1 = math.atan2(y, x)
    try:
        r = (x - L4 * math.cos(q1)) * math.cos(q1) + (y - L4 * math.sin(q1)) * math.sin(q1)
        z_rel = z - L1
        T_sq = z_rel ** 2 + r ** 2
        T = math.sqrt(T_sq)

        reach_max = L2 + L3
        reach_min = abs(L2 - L3)

        if T > reach_max:
            if T <= (reach_max + IK_REACH_TOL_MM):
                scale = (reach_max - IK_EDGE_EPS_MM) / T
                r = r * scale
                z_rel = z_rel * scale
                T = reach_max - IK_EDGE_EPS_MM
                T_sq = T * T
            else:
                return None

        if T < reach_min:
            if T >= max(0.0, reach_min - IK_REACH_TOL_MM):
                T = reach_min + IK_EDGE_EPS_MM
                T_sq = T * T
            else:
                return None

        if T == 0.0:
            return None

        A = max(-1.0, min(1.0, (T_sq - L2 ** 2 - L3 ** 2) / (2.0 * L2 * L3)))
        B = max(-1.0, min(1.0, (T_sq + L2 ** 2 - L3 ** 2) / (2.0 * L2 * T)))

        th2 = math.atan2(z_rel, r) + math.atan2(math.sqrt(max(0.0, 1.0 - B ** 2)), B)
        th3 = math.atan2(-math.sqrt(max(0.0, 1.0 - A ** 2)), A)

        j1_deg = math.degrees(q1)
        j2_deg = math.degrees(th2) - 90.0
        j3_deg = math.degrees(th2) + math.degrees(th3)

        for j1 in [j1_deg, j1_deg - 360.0, j1_deg + 360.0]:
            if kiem_tra_gioi_han(j1, j2_deg, j3_deg):
                return (j1, j2_deg, j3_deg)
    except:
        pass
    return None


def solve_fk(j1_deg, j2_deg, j3_deg):
    q1 = math.radians(j1_deg)
    q2 = math.radians(j2_deg + 90.0)
    q3 = math.radians(j3_deg - (j2_deg + 90.0))
    r_p = L2 * math.cos(q2) + L3 * math.cos(q2 + q3)
    x = math.cos(q1) * (r_p + L4)
    y = math.sin(q1) * (r_p + L4)
    z = L1 + L2 * math.sin(q2) + L3 * math.sin(q2 + q3)
    return x, y, z


def chay_toi_goc(j1, j2, j3):
    if not kiem_tra_gioi_han(j1, j2, j3):
        return False

    joints = [J1, J2, J3]
    J1.target_angle = float(j1)
    J2.target_angle = float(j2)
    J3.target_angle = float(j3)

    dur = plan_sync_motion(joints)
    if dur <= 0:
        return True

    ok = execute_motion(joints, dur)

    # Chi snap current_angle ve target neu thuc su chay du step.
    if ok:
        for j in joints:
            j.current_angle = j.target_angle
    return ok


# =========================================================
# KHOI TAO PHAN CUNG
# =========================================================
J1 = Joint(14, 15, 2, 40.0, 1200, 1000)
J2 = Joint(16, 17, 3, 40.0, 800, 600)
J3 = Joint(18, 19, 4, 40.0, 1200, 1000)
GRIPPER = ServoGripper(SERVO_GRIPPER_PIN)

da_khoi_dong_canh_tay = False


# =========================================================
# HOME / GRIPPER / CHU TRINH PICK-DROP
# =========================================================
def test_gripper_startup(sock=None):
    if not TEST_GRIPPER_AT_STARTUP:
        hien_thi_trang_thai("Khoi dong servo: bo qua test, mo kep an toan", sock)
        GRIPPER.open()
        return

    hien_thi_trang_thai("Khoi dong servo: CLOSE / dong kep", sock)
    GRIPPER.close()
    utime.sleep_ms(GRIPPER_TEST_WAIT_MS)

    hien_thi_trang_thai("Khoi dong servo: OPEN / mo kep", sock)
    GRIPPER.open()
    utime.sleep_ms(GRIPPER_TEST_WAIT_MS)


def auto_home(sock=None):
    hien_thi_trang_thai("AUTO_HOME: bat dau tim cong tac J1", sock)
    J1.dir_pin.value(1)
    while J1.limit_pin.value() == 0:
        J1.pul_pin.value(1)
        utime.sleep_us(10)
        J1.pul_pin.value(0)
        utime.sleep_us(2000)
    J1.current_angle = J1.target_angle = 97.0

    hien_thi_trang_thai("AUTO_HOME: da cham J1, tiep tuc J2/J3", sock)
    J2.dir_pin.value(1)
    J3.dir_pin.value(1)
    d2 = False
    d3 = False
    while not (d2 and d3):
        if not d2 and J2.limit_pin.value() == 1:
            J2.current_angle = J2.target_angle = 48.0
            d2 = True
            hien_thi_trang_thai("AUTO_HOME: J2 da cham cong tac", sock)
        if not d3 and J3.limit_pin.value() == 1:
            J3.current_angle = J3.target_angle = 23.0
            d3 = True
            hien_thi_trang_thai("AUTO_HOME: J3 da cham cong tac", sock)
        if not d2:
            J2.pul_pin.value(1)
            utime.sleep_us(10)
            J2.pul_pin.value(0)
        if not d3:
            J3.pul_pin.value(1)
            utime.sleep_us(10)
            J3.pul_pin.value(0)
        utime.sleep_us(2000)

    hien_thi_trang_thai("AUTO_HOME: ve goc HOME 0,0,0", sock)
    ok = ve_home(sock)
    hien_thi_trang_thai("AUTO_HOME: {}".format("OK" if ok else "LOI"), sock)
    return ok


def dang_o_home():
    return (
        abs(J1.current_angle - HOME_J1) <= HOME_TOL_DEG and
        abs(J2.current_angle - HOME_J2) <= HOME_TOL_DEG and
        abs(J3.current_angle - HOME_J3) <= HOME_TOL_DEG
    )


def ve_home(sock=None):
    hien_thi_trang_thai("Ve HOME: bat dau", sock)
    ok = chay_toi_goc(HOME_J1, HOME_J2, HOME_J3)
    utime.sleep_ms(300)

    if ok and dang_o_home():
        hien_thi_trang_thai("Ve HOME: OK", sock)
        return True

    hien_thi_trang_thai(
        "Ve HOME: LOI, current J=({:.2f},{:.2f},{:.2f})".format(
            J1.current_angle, J2.current_angle, J3.current_angle
        ),
        sock,
    )
    return False


def chu_trinh(x, y, z, is_pick, sock=None):
    """
    Chu trinh bat buoc:
    PICK: mo kep -> xuong vat -> dong kep -> nang an toan -> ve HOME -> moi tra True.
    DROP: toi vi tri tha -> mo kep -> nang an toan -> ve HOME -> moi tra True.

    Pi4 master se chi cho chu trinh tiep theo khi nhan DONE.
    Ham nay chi return True neu da ve HOME thanh cong.
    """
    ten_lenh = "GAP" if is_pick else "THA"
    hien_thi_trang_thai(
        "{}: nhan toa do x={:.1f}, y={:.1f}, z={:.1f}".format(ten_lenh, x, y, z),
        sock,
    )

    if z < Z_MIN_SAFE:
        hien_thi_trang_thai("ERROR: Z qua thap, z={:.1f}, Z_MIN_SAFE={:.1f}".format(z, Z_MIN_SAFE), sock)
        return False

    if x > (PICO_X_MAX_MM + PICO_X_TOL_MM):
        hien_thi_trang_thai("ERROR: X qua xa, x={:.1f}, max={:.1f}".format(x, PICO_X_MAX_MM), sock)
        return False

    # Pickup nen mo kep truoc khi ha xuong vat.
    if is_pick:
        hien_thi_trang_thai("GAP: mo kep truoc khi xuong vat", sock)
        GRIPPER.open(wait_ms=250)

    # 1) Giai IK va di xuong/di toi diem thao tac.
    hien_thi_trang_thai("{}: dang giai IK diem thao tac".format(ten_lenh), sock)
    ang = solve_ik(x, y, z)
    if not ang:
        hien_thi_trang_thai("ERROR: IK fail tai diem thao tac", sock)
        return False

    hien_thi_trang_thai(
        "{}: IK OK -> J1={:.2f}, J2={:.2f}, J3={:.2f}".format(ten_lenh, ang[0], ang[1], ang[2]),
        sock,
    )
    hien_thi_trang_thai("{}: dang di toi diem thao tac".format(ten_lenh), sock)
    if not chay_toi_goc(ang[0], ang[1], ang[2]):
        hien_thi_trang_thai("ERROR: Khong chay duoc toi diem thao tac", sock)
        return False

    utime.sleep_ms(300)

    # 2) Kep/tha.
    if is_pick:
        hien_thi_trang_thai("GAP: dong kep servo", sock)
        GRIPPER.close(wait_ms=500)
        hien_thi_trang_thai("GAP: da dong kep", sock)
    else:
        hien_thi_trang_thai("THA: mo kep servo", sock)
        GRIPPER.open(wait_ms=500)
        hien_thi_trang_thai("THA: da mo kep", sock)

    # 4) Bat buoc ve HOME truoc khi tra thanh cong.
    if REQUIRE_HOME_BEFORE_DONE:
        if not ve_home(sock):
            hien_thi_trang_thai("ERROR: chua ve HOME nen khong gui trang thai hoan tat", sock)
            return False
    else:
        ve_home(sock)

    hien_thi_trang_thai("{}: HOAN TAT, da ve HOME".format(ten_lenh), sock)
    return True


# =========================================================
# KET NOI WIFI / TCP CLIENT TO PI4
# =========================================================
hien_thi_trang_thai("Dang ket noi WiFi SSID={}...".format(WIFI_SSID))
wlan = network.WLAN(network.STA_IF)
wlan.active(True)
wlan.connect(WIFI_SSID, WIFI_PASS)
while not wlan.isconnected():
    utime.sleep(0.5)
hien_thi_trang_thai("WiFi da ket noi: {}".format(wlan.ifconfig()))


# =========================================================
# XU LY LENH TU PI4
# =========================================================
def xu_ly_lenh_arm(line, sock):
    global ARM_BUSY

    parts = line.split(',')
    if len(parts) < 5:
        hien_thi_trang_thai("ERROR: lenh thieu tham so: {}".format(line), sock)
        gui_phan_hoi(sock, "ERROR,BAD_ARM_COMMAND")
        return

    try:
        cmd = parts[0].strip()
        marker_id = parts[1].strip()
        x = float(parts[2])
        y = float(parts[3])
        z = float(parts[4])
    except:
        hien_thi_trang_thai("ERROR: lenh sai dinh dang", sock)
        gui_phan_hoi(sock, "ERROR,BAD_ARM_COMMAND")
        return

    if cmd not in ('P', 'D'):
        hien_thi_trang_thai("ERROR: lenh khong hop le cmd={}".format(cmd), sock)
        gui_phan_hoi(sock, "ERROR,UNKNOWN_ARM_COMMAND")
        return

    if ARM_BUSY:
        # Thuc te kho xay ra vi Pico dang blocking trong chu_trinh,
        # nhung de chan truong hop goi lai bat thuong.
        hien_thi_trang_thai("ERROR: tay may dang ban", sock)
        gui_phan_hoi(sock, "ERROR,ARM_BUSY")
        return

    ARM_BUSY = True
    try:
        hien_thi_trang_thai("Bat dau {} ID={}".format("GAP" if cmd == 'P' else "THA", marker_id), sock)
        ok = chu_trinh(x, y, z, cmd == 'P', sock)

        if ok:
            # KHONG gui bat ky LOG nao co chu DONE truoc dong nay.
            hien_thi_trang_thai("Gui trang thai hoan tat ve Pi4", sock)
            gui_phan_hoi(sock, "DONE,{},{}".format(cmd, marker_id))
        else:
            hien_thi_trang_thai("Gui ERROR ve Pi4", sock)
            gui_phan_hoi(sock, "ERROR,ARM_CYCLE_FAILED")
    finally:
        ARM_BUSY = False


while True:
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        hien_thi_trang_thai("Dang ket noi Pi4 {}:{}...".format(PI_IP, PI_PORT))
        sock.connect(socket.getaddrinfo(PI_IP, PI_PORT)[0][-1])
        hien_thi_trang_thai("Da ket noi Pi4", sock)
        gui_phan_hoi(sock, "LOG,ARM: Pico Arm da ket noi Pi4")

        if not da_khoi_dong_canh_tay:
            hien_thi_trang_thai("KHOI_DONG: bat dau CLOSE -> OPEN -> AUTO_HOME", sock)
            test_gripper_startup(sock)
            if not auto_home(sock):
                hien_thi_trang_thai("ERROR: AUTO_HOME that bai, khong nhan lenh ARM", sock)
                gui_phan_hoi(sock, "ERROR,AUTO_HOME_FAILED")
                raise Exception("AUTO_HOME_FAILED")
            da_khoi_dong_canh_tay = True
            hien_thi_trang_thai("KHOI_DONG: hoan tat, san sang nhan lenh", sock)

        rx_buffer = ""
        while True:
            data = sock.recv(1024)
            if not data:
                break
            try:
                rx_buffer += data.decode('utf-8')
            except:
                hien_thi_trang_thai("ERROR: khong decode duoc lenh tu Pi4", sock)
                gui_phan_hoi(sock, "ERROR,BAD_DECODE")
                continue

            while "\n" in rx_buffer:
                line, rx_buffer = rx_buffer.split("\n", 1)
                line = line.strip()
                if not line:
                    continue

                hien_thi_trang_thai("Nhan lenh: {}".format(line), sock)
                xu_ly_lenh_arm(line, sock)

    except Exception as e:
        hien_thi_trang_thai("Mat/loi ket noi Pi4: {}. Thu lai sau 2s".format(e))
        utime.sleep(2)
    finally:
        try:
            sock.close()
        except:
            pass






