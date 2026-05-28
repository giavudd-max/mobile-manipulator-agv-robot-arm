import math
import cv2
import numpy as np
from config import (
    CAMERA_ROBOT_X_MM,
    CAMERA_ROBOT_Y_MM,
    CAMERA_ROBOT_Z_MM,
    OBJECT_Z_MM,
    USE_FIXED_OBJECT_Z,
    MARKER_TO_GRASP_X_MM,
    MARKER_TO_GRASP_Y_MM,
    MARKER_TO_GRASP_Z_MM,
    CHECK_WORKSPACE_LIMITS,
    ROBOT_X_LIMIT_MM,
    ROBOT_Y_LIMIT_MM,
    ROBOT_Z_LIMIT_MM,
)

# Map an OpenCV camera-coordinate vector into the robot coordinate system requested:
#   robot +X = camera +Z / optical forward
#   robot +Y = camera LEFT = camera +X
#   robot +Z = camera UP = -camera +Y
R_ROBOT_FROM_CAMERA = np.array(
    [
        [0.0, 0.0, 1.0], # robot x 
        [1.0, 0.0, 0.0], # robot y 
        [0.0, -1.0, 0.0], # robot z 
    ],
    dtype=float,
)
CAMERA_ORIGIN_ROBOT_MM = np.array(
    [CAMERA_ROBOT_X_MM, CAMERA_ROBOT_Y_MM, CAMERA_ROBOT_Z_MM],
    dtype=float,
)
# độ lệch của cam so với gốc tọa độ của robot

# vị trí muốn cánh tay gắp ( lệch tâm marker bao nhiêu )
MARKER_TO_GRASP_OFFSET_MARKER_MM = np.array(
    [MARKER_TO_GRASP_X_MM, MARKER_TO_GRASP_Y_MM, MARKER_TO_GRASP_Z_MM],
    dtype=float,
)

# đổi tvect từ hệ mét sang mm
def tvec_to_camera_mm(tvec):
    
    arr = np.asarray(tvec, dtype=float).reshape(3)
    # np.asarray: ép về thành mảng numpy
    # .reshape(3): ép về dạng 1x3. ví dụ: [[1],[2],[3]] -> [1,2,3]
    # * 1000.0 : đổi sang hệ mét
    return arr * 1000.0

# đổi rvecvếang ma trận 3x3
def rvec_to_rotation_matrix(rvec):
    """
    Chuyển đổi vector quay (rotation vector - rvec) thành ma trận quay (rotation matrix) 3x3.
    Hàm này thường dùng để xử lý output rvec (ví dụ từ các hàm như cv2.solvePnP).
    """
    # Đảm bảo input là mảng numpy kiểu float và định dạng thành vector cột 3x1
    r = np.asarray(rvec, dtype=float).reshape(3, 1)
    
    # Sử dụng hàm Rodrigues của OpenCV để chuyển vector quay thành ma trận quay 3x3
    # Giá trị thứ hai trả về là ma trận Jacobian nên được bỏ qua (dùng _)

    R, _ = cv2.Rodrigues(r)
    # Công thức toán học: R = I + sin(θ)K + (1 - cos(θ))K^2
    # Cấu trúc TỔNG QUÁT của ma trận phản đối xứng K:
    # K = [[  0, -kz,  ky],
    #      [ kz,   0, -kx],
    #      [-ky,  kx,   0]]

    # Trường hợp 1: Quay quanh trục Z (k = [0, 0, 1])
    # Thay kx=0, ky=0, kz=1 vào công thức tổng quát:
    # K = [[ 0, -1,  0],
    #      [ 1,  0,  0],
    #      [ 0,  0,  0]] -> ĐÂY CHÍNH LÀ MA TRẬN TRONG ẢNH CỦA BẠN.

    # Trường hợp 2: Quay quanh trục X (k = [1, 0, 0])
    # K = [[ 0,  0,  0],
    #      [ 0,  0, -1],
    #      [ 0,  1,  0]]

    # Trường hợp 3: Quay quanh trục Y (k = [0, 1, 0])
    # K = [[ 0,  0,  1],
    #      [ 0,  0,  0],
    #      [-1,  0,  0]]

    # Trường hợp 4: Quay quanh một trục hỗn hợp (Ví dụ: rvec = [0.5, 0.5, 0])
    # Lúc này các số 1 và -1 sẽ được thay thế bằng các giá trị thập phân cụ thể.
    
    # Trả về ma trận quay 3x3
    return R
    """
    Chuyển đổi rotation vector (rvec) → rotation matrix (R 3x3)

    =========================
    Ý NGHĨA TOÁN HỌC
    =========================
    rvec (3x1):
        - Hướng của vector = trục quay
        - Độ dài = góc quay (radian)

    Ví dụ:
        rvec = [0, 0, π/2]
        → quay 90 độ quanh trục Z

    OpenCV dùng công thức Rodrigues để đổi rvec → R (3x3)

    =========================
    TẠI SAO CẦN MA TRẬN 3x3?
    =========================
    Vì:
        - rvec KHÔNG thể nhân trực tiếp với điểm
        - R thì có thể:

        X_cam = R @ X_obj + tvec

    → Đây là công thức quan trọng nhất trong 3D vision

    =========================
    VÍ DỤ CỤ THỂ
    =========================
    Cho:
        rvec = [0, 0, π/2]   # quay 90° quanh Z
        tvec = [1, 0, 0]     # tịnh tiến sang phải 1

        X_obj = [1, 0, 0]    # điểm trong hệ object

    Bước 1: đổi rvec → R

        R =
        [[ 0, -1,  0],
         [ 1,  0,  0],
         [ 0,  0,  1]]

    Bước 2: quay điểm

        R @ X_obj = [0, 1, 0]

    Bước 3: tịnh tiến

        X_cam = [0,1,0] + [1,0,0] = [1,1,0]

    → Kết quả:
        Điểm ban đầu (1,0,0)
        → quay thành (0,1,0)
        → dịch thành (1,1,0)

    =========================
    TÓM LẠI
    =========================
    - rvec: mô tả phép quay (dạng nén)
    - R: dùng để tính toán thực tế
    - tvec: vị trí object trong hệ camera

    Công thức cốt lõi:
        X_cam = R @ X_obj + tvec
    """


def camera_point_to_robot_mm(point_camera_mm):
    """
    Thực hiện phép biến đổi Affine: P_robot = (R * P_camera) + T
    
    Trong đó:
    - P_camera: Vector tọa độ điểm trong hệ Camera (x_c, y_c, z_c)
    - R: Ma trận xoay (Rotation Matrix) để đồng nhất hướng các trục
    - T: Vector tịnh tiến (Translation Vector) để dời gốc tọa độ về chân đế Robot
    """
    
    # 1. Biểu diễn điểm P_camera dưới dạng vector toán học:
    # P_camera = [x_c, y_c, z_c]^T
    # Đây là khoảng cách từ vật đến ống kính tính theo hệ trục của Camera.
    p_cam = np.asarray(point_camera_mm, dtype=float).reshape(3)
    
    # 2. Thực hiện phép nhân Ma trận: P_rotated = R_robot_from_camera * P_camera
    # Phép toán: 
    # [x_r']   [r11 r12 r13]   [x_c]
    # [y_r'] = [r21 r22 r23] * [y_c]
    # [z_r']   [r31 r32 r33]   [z_c]
    #
    # Mục đích: "Xoay" các giá trị tọa độ từ quy ước Camera sang quy ước Robot.
    # Ví dụ: Giá trị z_c (độ sâu cam) sẽ được ánh xạ thành x_r' (độ tiến robot).
    rotated_point = R_ROBOT_FROM_CAMERA.dot(p_cam)
    
    # 3. Thực hiện phép cộng Vector: P_robot = T_camera_origin + P_rotated
    # Phép toán:
    # [X_final]   [X_offset]   [x_r']
    # [Y_final] = [Y_offset] + [y_r']
    # [Z_final]   [Z_offset]   [z_r']
    #
    # Trong đó T_camera_origin (CAMERA_ORIGIN_ROBOT_MM) là tọa độ của Camera
    # khi lấy gốc tọa độ tại chân đế Robot[cite: 1, 4].
    # Bước này hoàn tất việc dời "điểm mốc" từ ống kính về đế Robot.
    return CAMERA_ORIGIN_ROBOT_MM + rotated_point

def marker_pose_to_robot(rvec, tvec):
    # Use BOTH rvec and tvec.
    # tvec gives the marker center position in camera coordinates.
    # rvec gives marker tilt/orientation, and is used here to rotate the optional
    # marker-frame offset from marker center to gripper target.
    marker_center_cam_mm = tvec_to_camera_mm(tvec)
    R_cam_marker = rvec_to_rotation_matrix(rvec)

    # Tilt-aware grasp point in camera coordinates.
    grasp_point_cam_mm = marker_center_cam_mm + R_cam_marker.dot(MARKER_TO_GRASP_OFFSET_MARKER_MM)
    grasp_point_robot_mm = camera_point_to_robot_mm(grasp_point_cam_mm)

    measured_z_mm = float(grasp_point_robot_mm[2])
    if USE_FIXED_OBJECT_Z:
        grasp_point_robot_mm[2] = OBJECT_Z_MM

    # Xử lý Robot X: Trừ đi 20
    grasp_point_robot_mm[0] -= 45.0
    
    # Xử lý Robot Y: Dương thì cộng 5, Âm hoặc bằng 0 thì trừ 5
    if grasp_point_robot_mm[1] > 0:
        grasp_point_robot_mm[1] -= 42.0
    else:
        grasp_point_robot_mm[1] += 42.0


    rvec_cam = np.asarray(rvec, dtype=float).reshape(3)
    tvec_cam_m = np.asarray(tvec, dtype=float).reshape(3)

    debug = {
        "cam_x_mm": float(marker_center_cam_mm[0]),
        "cam_y_mm": float(marker_center_cam_mm[1]),
        "cam_z_mm": float(marker_center_cam_mm[2]),
        "grasp_cam_x_mm": float(grasp_point_cam_mm[0]),
        "grasp_cam_y_mm": float(grasp_point_cam_mm[1]),
        "grasp_cam_z_mm": float(grasp_point_cam_mm[2]),
        "measured_robot_z_mm": measured_z_mm,
        "sent_robot_z_mm": float(grasp_point_robot_mm[2]),
        "raw_rvec_x": float(rvec_cam[0]),
        "raw_rvec_y": float(rvec_cam[1]),
        "raw_rvec_z": float(rvec_cam[2]),
        "raw_tvec_x_m": float(tvec_cam_m[0]),
        "raw_tvec_y_m": float(tvec_cam_m[1]),
        "raw_tvec_z_m": float(tvec_cam_m[2]),
    }
    return (
        float(grasp_point_robot_mm[0]),
        float(grasp_point_robot_mm[1]),
        float(grasp_point_robot_mm[2]),
        debug,
    )


def is_inside_workspace(x_mm, y_mm, z_mm):
    if not CHECK_WORKSPACE_LIMITS:
        return True
    return (
        ROBOT_X_LIMIT_MM[0] <= x_mm <= ROBOT_X_LIMIT_MM[1]
        and ROBOT_Y_LIMIT_MM[0] <= y_mm <= ROBOT_Y_LIMIT_MM[1]
        and ROBOT_Z_LIMIT_MM[0] <= z_mm <= ROBOT_Z_LIMIT_MM[1]
    )


def should_send_pose(last_pose, pose, min_delta_mm, min_delta_deg):
    if last_pose is None:
        return True
    
    # Ép về mảng 3 phần tử (X, Y, Z) thay vì 6 như code cũ
    last_pose3 = np.asarray(last_pose, dtype=float).reshape(3)
    pose3 = np.asarray(pose, dtype=float).reshape(3)
    
    # Chỉ tính toán khoảng cách dịch chuyển của X, Y, Z
    delta_xyz = float(np.linalg.norm(pose3 - last_pose3))
    
    return delta_xyz >= min_delta_mm
