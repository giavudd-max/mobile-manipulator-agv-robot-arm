"""
geometry.py
===========

Nhóm hàm hình học phục vụ cho bài toán bám đường (path tracking), đặc biệt là
kiểu điều khiển Pure Pursuit.

File này xử lý các việc như:
- chiếu vị trí robot lên đoạn thẳng của path,
- tìm vị trí gần nhất trên toàn path,
- đổi giữa tham số chiều dài dọc path (s) và tọa độ (x, y),
- chuyển mục tiêu sang hệ trục robot,
- tính độ cong kappa để ra lệnh quay.
"""

import math
from utils_math import clamp, dist2, seg_len


def project_point_to_segment(px, py, x1, y1, x2, y2):
    """
    Chiếu điểm P(px, py) xuống đoạn thẳng nối A(x1, y1) -> B(x2, y2).

    Hàm trả về:
    - qx, qy : tọa độ điểm chiếu gần nhất trên đoạn
    - t      : tham số nội suy trên đoạn, nằm trong [0, 1]
               * t = 0  -> đúng đầu đoạn A
               * t = 1  -> đúng cuối đoạn B
    - d2     : bình phương khoảng cách từ P đến điểm chiếu

    Giải thích ý tưởng:
    1. Tạo vector đoạn thẳng AB = (vx, vy)
    2. Tính vị trí chiếu của P lên đường thẳng AB bằng tích vô hướng
    3. Ép t về [0, 1] để đảm bảo điểm chiếu nằm trên ĐOẠN, không vượt ra ngoài
    4. Nội suy ra điểm q = A + t * AB

    Trường hợp đặc biệt:
    - Nếu đoạn quá ngắn (gần như một điểm), hàm coi luôn A là điểm gần nhất.
    """
    vx = x2 - x1
    vy = y2 - y1
    L2 = vx * vx + vy * vy

    # Đoạn thẳng gần như bị co thành một điểm.
    if L2 < 1e-12:
        return x1, y1, 0.0, dist2(px, py, x1, y1)

    # t là tỷ lệ vị trí điểm chiếu trên đường thẳng AB.
    t = ((px - x1) * vx + (py - y1) * vy) / L2

    # Ép t vào [0, 1] để nó nằm trên đoạn thật sự.
    t = clamp(t, 0.0, 1.0)

    qx = x1 + t * vx
    qy = y1 + t * vy
    d2 = dist2(px, py, qx, qy)
    return qx, qy, t, d2


def build_path_s(path):
    """
    Tạo mảng `cum_s` = chiều dài tích lũy dọc theo path.

    Ví dụ:
    path có các điểm:
        P0 -> P1 -> P2

    Thì:
    - cum_s[0] = 0.0
    - cum_s[1] = độ dài P0->P1
    - cum_s[2] = độ dài P0->P1 + P1->P2

    Ý nghĩa:
    - Giúp biểu diễn path bằng tham số 1 chiều `s`
    - Rất tiện để tìm lookahead point ở vị trí "cách hiện tại Ld mét"
    """
    cum_s = [0.0]
    for i in range(len(path) - 1):
        x1, y1 = path[i]
        x2, y2 = path[i + 1]
        cum_s.append(cum_s[-1] + seg_len(x1, y1, x2, y2))
    return cum_s


def find_closest_s_on_path(path, cum_s, x, y, seg_start=0, seg_end=None):
    """
    Tìm điểm gần nhất trên path đối với robot đang ở vị trí (x, y).

    Kết quả trả về:
    - best_s   : vị trí dọc path (theo mét) của điểm gần nhất
    - best_seg : chỉ số segment chứa điểm gần nhất
    - best_qx, best_qy : tọa độ điểm gần nhất
    - best_d2  : bình phương khoảng cách từ robot đến điểm đó

    Tham số `seg_start`, `seg_end` cho phép chỉ tìm trong một đoạn nhỏ của path
    thay vì quét toàn bộ. Đây là tối ưu rất hữu ích vì:
    - robot thường di chuyển tiến dần trên path,
    - segment gần nhất ở hiện tại thường chỉ quanh segment trước đó.

    Nhờ vậy code nhẹ hơn, phù hợp cho vi điều khiển.
    """
    nseg = len(path) - 1

    # Chuẩn hóa khoảng tìm kiếm để tránh truy cập ngoài mảng.
    if seg_start < 0:
        seg_start = 0
    if seg_start > nseg - 1:
        seg_start = nseg - 1

    if seg_end is None or seg_end > nseg - 1:
        seg_end = nseg - 1
    if seg_end < seg_start:
        seg_end = seg_start

    best_d2 = 1e18
    best_s = 0.0
    best_seg = seg_start
    best_qx = path[0][0]
    best_qy = path[0][1]

    # Duyệt từng segment, chiếu vị trí robot lên segment đó.
    for i in range(seg_start, seg_end + 1):
        x1, y1 = path[i]
        x2, y2 = path[i + 1]

        qx, qy, t, d2 = project_point_to_segment(x, y, x1, y1, x2, y2)
        if d2 < best_d2:
            best_d2 = d2
            segL = seg_len(x1, y1, x2, y2)

            # best_s = tổng chiều dài tới đầu segment + phần nằm trong segment hiện tại
            best_s = cum_s[i] + t * segL
            best_seg = i
            best_qx = qx
            best_qy = qy

    return best_s, best_seg, best_qx, best_qy, best_d2


def point_at_s(path, cum_s, s_query):
    """
    Lấy tọa độ (x, y) của một điểm nằm tại vị trí `s_query` trên path.

    Đây là phép ngược với việc dùng `cum_s`:
    - biết khoảng cách dọc path
    - tìm ra điểm tương ứng ngoài mặt phẳng

    Dùng rất nhiều cho lookahead point trong Pure Pursuit.

    Nếu:
    - s_query <= 0      -> trả về điểm đầu path
    - s_query >= cuối   -> trả về điểm cuối path
    - còn lại           -> tìm segment chứa s_query rồi nội suy tuyến tính
    """
    if s_query <= 0.0:
        return path[0][0], path[0][1]

    total_len = cum_s[-1]
    if s_query >= total_len:
        return path[-1][0], path[-1][1]

    for i in range(len(path) - 1):
        if cum_s[i] <= s_query <= cum_s[i + 1]:
            x1, y1 = path[i]
            x2, y2 = path[i + 1]
            ds = cum_s[i + 1] - cum_s[i]

            # Nếu segment quá ngắn, tránh chia cho số rất nhỏ.
            if ds < 1e-12:
                return x1, y1

            t = (s_query - cum_s[i]) / ds
            x = x1 + t * (x2 - x1)
            y = y1 + t * (y2 - y1)
            return x, y

    # Trường hợp an toàn cuối cùng, dù gần như không nên xảy ra.
    return path[-1][0], path[-1][1]


def to_robot_frame(x, y, theta, xg, yg):
    """
    Đổi tọa độ điểm mục tiêu (xg, yg) từ hệ trục toàn cục sang hệ trục robot.

    Hệ global:
    - gắn với mặt đất / bản đồ

    Hệ robot:
    - trục x tiến về phía trước robot
    - trục y lệch sang bên trái robot (theo quy ước đang dùng)

    Kết quả:
    - xr: mục tiêu nằm bao xa phía trước / phía sau robot
    - yr: mục tiêu lệch ngang bao nhiêu so với robot

    Đây là bước rất quan trọng cho Pure Pursuit vì công thức độ cong thường
    được viết trong hệ trục gắn với robot.
    """
    dx = xg - x
    dy = yg - y

    # Phép quay ngược theo hướng robot để đưa điểm từ global -> robot frame.
    xr = math.cos(theta) * dx + math.sin(theta) * dy
    yr = -math.sin(theta) * dx + math.cos(theta) * dy
    return xr, yr


def pure_pursuit_kappa(xr, yr):
    """
    Tính độ cong quỹ đạo `kappa` theo công thức Pure Pursuit.

    Với lookahead point trong hệ robot là (xr, yr), công thức dùng:
        kappa = 2 * yr / (xr^2 + yr^2)

    Ý nghĩa:
    - yr > 0  -> mục tiêu nằm lệch trái -> robot cần cong sang trái
    - yr < 0  -> mục tiêu nằm lệch phải -> robot cần cong sang phải
    - |kappa| càng lớn -> cần quay càng gắt

    Nếu lookahead point quá gần gốc tọa độ robot, mẫu số gần 0 nên hàm trả 0
    để tránh số quá lớn hoặc gây nhiễu điều khiển.
    """
    L2 = xr * xr + yr * yr
    if L2 < 1e-6:
        return 0.0
    return 2.0 * yr / L2
