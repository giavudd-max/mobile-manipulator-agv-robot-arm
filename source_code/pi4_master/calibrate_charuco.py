import glob # Thư viện dùng để lấy nhiều file theo mẫu
import os   # dùng để tạo thư mục, quản lý đường dẫn
import cv2  # thư viện xử lý ảnh 
import numpy as np  # thư viện tính toán số học, xử lý ma trận 

# Cau hinh board phai trung voi create_charuco.py va board da in.
SQUARES_X = 5   # số ô theo chiều ngang
SQUARES_Y = 7   # số ô theo chiều dọc
SQUARE_LENGTH = 0.03      # 3 cm
MARKER_LENGTH = 0.022     # 2.2 cm
ARUCO_DICT = cv2.aruco.DICT_6X6_100 # chọn bộ ARUCO (6x6, 100 markers)
IMAGE_DIR = "charuco_images"  # thư mục chứa ảnh 
MIN_CORNERS = 24 # Số góc tối thiểu để chấp nhận 1 tấm ảnh
MIN_VALID_IMAGES = 20 # Số ảnh tối thiểu để chấp nhận

aruco_dict = cv2.aruco.getPredefinedDictionary(ARUCO_DICT) # lấy bảng mã để detact marker
# ID 0 có pattern bit như nào
# ID 1 có pattern bit như nào
# ID 2 có pattern bit như nào
# ...
# ID 99 có pattern bit như nào
board = cv2.aruco.CharucoBoard(
    (SQUARES_X, SQUARES_Y),
    SQUARE_LENGTH,
    MARKER_LENGTH,
    aruco_dict,
)
# dùng để tạo board charuco
# Board có kích thước 5 x 7 ô.
# Mỗi ô dài 0.03 m.
# Marker bên trong dài 0.022 m.
# Marker dùng dictionary 6x6_100. 

detector = cv2.aruco.CharucoDetector(board)
# dùng thông tin bên trên để detact board
# ảnh đầu vào
# → tìm ArUco markers
# → đọc ID markers
# → suy ra các góc ChArUco
# → trả về tọa độ pixel của các góc đó

image_paths = sorted(glob.glob(os.path.join(IMAGE_DIR, "*.jpg")))
# os.path.join(IMAGE_DIR, "*.jpg")
# -> tạo ra chuỗi đường dẫn mẫu, ví dụ: "charuco_images/*.jpg"
# -> "*.jpg" nghĩa là mọi file có đuôi .jpg trong thư mục IMAGE_DIR

# glob.glob(...)
# -> dùng đường dẫn mẫu đó để tìm thật sự tất cả file .jpg trong thư mục
# -> trả về danh sách đường dẫn file, ví dụ:
#    ["charuco_images/img_01.jpg", "charuco_images/img_02.jpg", ...]

# sorted(...)
# -> sắp xếp danh sách đường dẫn theo thứ tự chữ cái / alphabet

if not image_paths:
    raise RuntimeError("Khong tim thay anh trong thu muc {}/".format(IMAGE_DIR))

all_obj_points = [] # danh sách lưu tọa độ thật
all_img_points = [] # danh sách lưu tọa độ pixel
image_size = None # biến để lưu kích thước ảnh
valid_count = 0 # biến đếm số ảnh hợp lệ cho calibration
os.makedirs("debug_detected", exist_ok=True) # dùng để tạo thư mục có tên là debug_detected để lát lưu lại những ảnh đã debug

for path in image_paths:
    img = cv2.imread(path)
    if img is None:
        print("Bo qua anh loi:", path)
        continue

    image_size = (img.shape[1], img.shape[0]) # lưu kích thước ảnh
    charuco_corners, charuco_ids, marker_corners, marker_ids = detector.detectBoard(img)
    # detector.detectBoard(img): đối tượng. hàm (đầu vào) -> Dùng object detector để chạy hàm detectBoard() trên ảnh img với detector là một bộ phát hiện ChArUco board 
    # dùng để detact board charuco
    # charuco_corners : tọa độ pixel của các góc giao nhau trong board charuco
    # charuco_ids : số của các góc giao nhau trong board charuco
    # marker_corners : tọa độ pixel của các góc marker
    # marker_ids : ID của các góc marker
    # => tất cả những cái trên đều là danh sách mảng

    

    if charuco_ids is None or len(charuco_ids) < MIN_CORNERS:
        print("Bo qua {}: qua it Charuco corners".format(path))
        continue
    # kiểm tra xem charuco_ids có rỗng hay không và số lượng các góc có nhỏ hơn MIN_CORNERS
    # nếu nhỏ hơn -> báo lỗi và bỏ qua ảnh 

    obj_points, img_points = board.matchImagePoints(charuco_corners, charuco_ids)
    # board.matchImagePoints(charuco_corners, charuco_ids):
    # - Dựa vào charuco_ids để biết mỗi charuco_corner là góc số mấy trên board.
    # - Từ ID đó, board lấy ra tọa độ thật 3D tương ứng của góc đó trên ChArUco board.
    # - Đồng thời giữ lại tọa độ pixel 2D tương ứng đã detect được trong ảnh.
    #
    # Kết quả trả về:
    # - obj_points: tọa độ thật 3D của các góc trên board, dạng (X, Y, 0)
    # - img_points: tọa độ pixel 2D của các góc đó trên ảnh, dạng (u, v)
    #
    # Hai mảng này cùng thứ tự:
    # - obj_points[i] và img_points[i] là cùng một góc ChArUco.
    #
    # Ví dụ:
    # - charuco_ids[i] = 5
    # - charuco_corners[i] = (320.5, 210.2)
    # => img_points[i] = (320.5, 210.2)
    # => obj_points[i] = tọa độ thật của góc ID 5 trên board, ví dụ (0.06, 0.09, 0)
    if len(obj_points) < MIN_CORNERS or len(img_points) < MIN_CORNERS:
        print("Bo qua {}: khong du point sau matchImagePoints".format(path))
        continue
    # kiểm tra xem tọa độ thực và tọa độ pixel có đủ số lượng không

    all_obj_points.append(obj_points)
    all_img_points.append(img_points)
    valid_count += 1
    print("OK: {}, so corners = {}".format(path, len(charuco_ids)))

if valid_count < MIN_VALID_IMAGES:
    raise RuntimeError(
        "Chi co {} anh hop le. Nen co it nhat {}-15 anh tot.".format(valid_count, MIN_VALID_IMAGES)
    )

# thuật toán cốt lõi của file code này
rms, camera_matrix, dist_coeffs, rvecs, tvecs = cv2.calibrateCamera(
    all_obj_points,   # Tọa độ thật 3D của các góc ChArUco trên board, dạng (X, Y, 0).
                      # Đây là các điểm ngoài đời, tính theo mét vì SQUARE_LENGTH = 0.03.

    all_img_points,   # Tọa độ pixel 2D tương ứng của các góc đó trên ảnh, dạng (u, v).
                      # Mỗi img_points[i] phải khớp với obj_points[i].

    image_size,       # Kích thước toàn bộ khung hình ảnh, dạng (width, height).
                      # Ví dụ: (1280, 720).

    None,             # Camera matrix ban đầu.
                      # None nghĩa là chưa có giá trị ban đầu, để OpenCV tự ước lượng.

    None,             # Distortion coefficients ban đầu.
                      # None nghĩa là chưa có giá trị ban đầu, để OpenCV tự ước lượng.
)

# cv2.calibrateCamera(...) dùng các cặp:
# tọa độ thật 3D trên board  <->  tọa độ pixel 2D trên ảnh
# để tìm bộ tham số camera sao cho khi chiếu điểm thật lên ảnh,
# điểm chiếu ra gần nhất với điểm pixel detect được.

# Kết quả trả về:
# - rms:
#   Sai số reprojection trung bình.
#   RMS càng nhỏ thì calibration càng tốt.

# - camera_matrix:
#   Ma trận nội tại camera K:
#       [fx  0  cx]
#       [0  fy  cy]
#       [0   0   1]
#   Trong đó fx, fy là tiêu cự theo pixel,
#   cx, cy là tọa độ tâm ảnh.

# - dist_coeffs:
#   Các hệ số méo lens của camera.
#   Thường gồm: k1, k2, p1, p2, k3.

# - rvecs:
#   Danh sách vector quay của board trong từng ảnh calibration.
#   rvecs[i] mô tả board ở ảnh thứ i xoay như thế nào so với camera.

# - tvecs:
#   Danh sách vector tịnh tiến của board trong từng ảnh calibration.
#   tvecs[i] mô tả board ở ảnh thứ i nằm ở đâu so với camera.


print("\n=== KET QUA CALIBRATION ===")
print("So anh hop le:", valid_count)
print("Image size:", image_size)
print("RMS reprojection error:", rms)
print("camera_matrix:\n", camera_matrix)
print("dist_coeffs:\n", dist_coeffs)

np.save("camera_matrix.npy", camera_matrix)
np.save("dist_coeffs.npy", dist_coeffs)

print("\nDa luu:")
print("- camera_matrix.npy")
print("- dist_coeffs.npy")
print("- debug_detected/  anh da ve corners de kiem tra")

# Ý tưởng chính của bài toán calibrate để tìm ra matrix đồng thời là dist_coeffs < độ méo ảnh >:
# xuất phát từ việc ta có 2 đại lượng được biết đó là tọa độ ảnh thật ( trên board charuco) và đồng thời là tọa độ pixel
# dễ thấy rằng nếu ta gọi tọa độ ảnh thật là bj; tọa độ pixel là qij => bj -> camera -> qij
# từ đó ta có được công thức của lỗ kim (cách làm chính để có thể tìm ra được thực chất camera là gì:
# Công thức camera lỗ kim / pinhole camera model:
#
# 1. Đổi điểm thật trên board sang hệ tọa độ camera:
#
#       P_camera = R * P_board + t
#
# Trong đó:
#       P_board = [X_board, Y_board, Z_board]^T
#           là tọa độ thật của điểm trong hệ tọa độ board/object.
#
#       P_camera = [X_camera, Y_camera, Z_camera]^T
#           là tọa độ của điểm đó trong hệ tọa độ camera.
#
#       R
#           là ma trận quay, mô tả board/object xoay như thế nào so với camera.
#
#       t
#           là vector tịnh tiến, mô tả board/object nằm ở đâu so với camera.
#
#
# 2. Chiếu điểm 3D trong hệ camera lên mặt phẳng ảnh chuẩn hóa:
#
#       x = X_camera / Z_camera
#       y = Y_camera / Z_camera
#
# Trong đó:
#       (x, y)
#           là tọa độ ảnh chuẩn hóa, chưa phải tọa độ pixel.
#
#       Z_camera
#           là độ sâu của điểm theo trục nhìn của camera.
#
#
# 3. Đổi tọa độ chuẩn hóa sang tọa độ pixel bằng camera matrix K:
#
#       u = fx * x + cx
#       v = fy * y + cy
#
# Trong đó:
#       (u, v)
#           là tọa độ pixel trên ảnh.
#
#       fx, fy
#           là tiêu cự của camera theo đơn vị pixel.
#
#       cx, cy
#           là tọa độ tâm ảnh / principal point.
#
#
# 4. Viết dưới dạng ma trận:
#
#       s * [u, v, 1]^T = K * [R | t] * [X_board, Y_board, Z_board, 1]^T
#
# Trong đó:
#
#       K = [ fx   0   cx ]
#           [  0  fy   cy ]
#           [  0   0    1 ]
#
#       s
#           là hệ số tỉ lệ trong tọa độ đồng nhất / homogeneous coordinate.
#           Trong mô hình lỗ kim lý tưởng, s thường tương ứng với Z_camera.
#
#
# 5. Nếu có méo lens thì sau khi tính được (x, y),
#    ta áp dụng méo lens trước khi đổi sang pixel:
#
#       (x, y) -> (x_bi_meo, y_bi_meo)
#
# Sau đó:
#
#       u = fx * x_bi_meo + cx
#       v = fy * y_bi_meo + cy
#
#
# Trong cv2.calibrateCamera, OpenCV tự tìm:
#
#       K, dist_coeffs, rvecs, tvecs
#
# sao cho tọa độ pixel dự đoán (u, v)
# gần nhất với tọa độ pixel thật detect được trên ảnh.
