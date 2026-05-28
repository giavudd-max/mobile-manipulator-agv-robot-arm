# =========================
# Cấu hình Raspberry Pi 4 + camera + robot
# Đơn vị cho các lệnh TCP của robot: milimét (mm).
# Pi4 vẫn sử dụng MARKER_LENGTH của ArUco theo mét vì hàm solvePnP của OpenCV sử dụng mét ở đây.
# =========================

# ArUco
MARKER_LENGTH = 0.019  # mét, phải khớp với kích thước thực tế của marker được in ra
ARUCO_DICT = "DICT_6X6_100"
TARGET_IDS_PRIORITY = [0,1,2]       

# Camera
FRAME_WIDTH = 1280
FRAME_HEIGHT = 960
FRAME_RATE = 60

# Các giá trị hợp lệ: "NONE", "CW_90", "CCW_90", "ROTATE_180".
# Để sửa hình ảnh theo chiều kim đồng hồ, hãy xoay khung hình ngược chiều kim đồng hồ ở đây.
FRAME_ROTATION = "CCW_90"

CAMERA_MATRIX_FILE = "camera_matrix.npy"
DIST_COEFFS_FILE = "dist_coeffs.npy"

# TCP/IP. Pi 4 là TCP server. Pico W là TCP client.
PI_HOST = "0.0.0.0"

# Master Pi4 mới dùng 3 cổng riêng:
# - PI_ARM_PORT: Pico W cánh tay robot kết nối vào Pi4
# - PI_AGV_PORT: ESP32 AGV kết nối vào Pi4
# - PI_WS_PORT : Laptop GUI kết nối WebSocket vào Pi4
PI_ARM_PORT = 5000
PI_AGV_PORT = 5002
PI_WS_PORT = 8765

# Giữ PI_PORT để các file cũ nếu còn import vẫn chạy được.
PI_PORT = PI_ARM_PORT

TCP_RESPONSE_TIMEOUT_SEC = 35.0

# Gửi lệnh
AUTO_SEND = True       # False = chỉ gửi khi nhấn phím S trên cửa sổ OpenCV
SEND_PERIOD_SEC = 8.0
MIN_SEND_DELTA_MM = 7.0 # nếu tọa độ thay đổi dưới 7mm thì chưa cần gửi lại
MIN_SEND_DELTA_DEG = 8.0 # nếu góc quay thay đổi dưới 8 độ thì chưa cần gửi lại

# Hiển thị và làm mượt
# hệ số ổn định
SMOOTH_ALPHA = 0.8    # 1.0 = không làm mượt; 0.4-0.7 = ổn định hơn
# hệ số làm mượt sẽ được sử dụng ở bước cuối khi đã đổi sang tọa độ robot -> làm mượt để tránh các nhiễu -> gửi lên pico để nó không bị rung
SHOW_AXES = True
# nếu là true thì chương trình sẽ vẽ trục tọa độ lên ảnh để xem debug Rvect và Tvect có hợp lý hay không
WINDOW_NAME = "pi4_aruco_to_robot_tcp_mm_rvec_tvec"

# ============================================================
# HỆ TỌA ĐỘ ROBOT DO NGƯỜI DÙNG YÊU CẦU
# ============================================================
# Trục của robot, đơn vị mm:
#   +X: từ sau ra trước, thẳng góc với mặt camera / hướng quang học
#   +Y: vuông góc với cạnh TRÁI của camera
#   +Z: hướng lên trên từ mặt đất
#
# Trục camera OpenCV sau khi điều chỉnh bằng FRAME_ROTATION:
#   +camera_x: sang phải trong hình ảnh
#   +camera_y: hướng xuống trong hình ảnh
#   +camera_z: hướng về phía trước / ra khỏi ống kính camera
#
# Do đó mã này ánh xạ camera -> robot như sau:
#   robot_X = CAMERA_ROBOT_X_MM + camera_z
#   robot_Y = CAMERA_ROBOT_Y_MM + camera_x
#   robot_Z = CAMERA_ROBOT_Z_MM + camera_y
#
# Người dùng cung cấp vị trí đặt camera so với gốc tọa độ gốc của robot:
#   X = 7.5 cm = 75 mm
#   Z = 4.2 cm = 42 mm
CAMERA_ROBOT_X_MM = 75.0
CAMERA_ROBOT_Y_MM = 5.0    # không được cung cấp; hãy đặt giá trị này nếu camera bị lệch sang trái/phải so với gốc tọa độ robot
CAMERA_ROBOT_Z_MM = 88.0

# Vật thể luôn ở mức 5 cm trên mặt đất.
OBJECT_Z_MM = 160.0


# Nếu True, giá trị Z gửi tới Pico W luôn là OBJECT_Z_MM.
# Điều này phù hợp với lưu ý của bạn rằng vật thể luôn cách mặt đất 5 cm.
# Nếu False, Z được tính toán từ tvec dưới dạng CAMERA_ROBOT_Z_MM - camera_y_mm.
USE_FIXED_OBJECT_Z = True

# Tùy chọn hiệu chỉnh từ tâm marker ArUco đến điểm mục tiêu gắp thực tế.
# Vector này được biểu diễn trong khung tọa độ của MARKER và được xoay bởi rvec.
# Giữ tất cả ở mức 0 nếu tâm marker chính xác là điểm bạn muốn gắp.
# Nếu vật thể bị nghiêng, sử dụng độ lệch khung marker này giúp hiệu chỉnh theo độ nghiêng.
MARKER_TO_GRASP_X_MM = 0.0
MARKER_TO_GRASP_Y_MM = 0.0
MARKER_TO_GRASP_Z_MM = 0.0

# An toàn: không gửi tới các mục tiêu nằm ngoài không gian làm việc ước tính này.
# Đặt CHECK_WORKSPACE_LIMITS = False nếu bạn muốn vô hiệu hóa bộ lọc này.

CHECK_WORKSPACE_LIMITS = True
ROBOT_X_LIMIT_MM = (0.0, 330.0)
ROBOT_Y_LIMIT_MM = (-180.0, 300.0)
ROBOT_Z_LIMIT_MM = (0.0, 300.0)
# ============================================================
# CẤU HÌNH MASTER PI4 MỚI: CĂN CHỈNH KHOẢNG CÁCH GẮP
# ============================================================
# Các giá trị này dùng trong master_pi4.py khi xe đã tới vùng pickup.
# Nếu DIST = sqrt(X^2 + Y^2) nằm ngoài khoảng MIN/MAX thì Pi4 sẽ gửi mission "adjust" cho AGV.
# Nếu DIST nằm trong khoảng này, Y không lệch quá nhiều và trong workspace thì Pi4 gửi lệnh P,ID,x,y,z cho Pico.
PICK_DISTANCE_MIN_MM = 230.0
PICK_DISTANCE_MAX_MM = 330.0
PICK_DISTANCE_TARGET_MM = 275.0

# ============================================================
# CẤU HÌNH MASTER PI4 MỚI: VỊ TRÍ THẢ THEO ID
# ============================================================
# Đơn vị mm, theo hệ tọa độ tay robot.
# Hãy đo và chỉnh lại các tọa độ này theo khay/vị trí thả thật của bạn.
# Lệnh gửi xuống Pico vẫn giữ nguyên dạng: D,ID,x,y,z
DROP_POSITIONS_BY_ID = {
    0: (260.0, -80.0, 110.0),
    1: (260.0,   0.0, 110.0),
    2: (260.0,  80.0, 110.0),
}


