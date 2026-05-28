import cv2
import numpy as np

# =====================================================================
# HÀM 1: KHỞI TẠO BỘ NHẬN DIỆN ARUCO
# Mục đích: Chuẩn bị sẵn một "cỗ máy" để quét và tìm các marker trong ảnh.
# =====================================================================
def create_aruco_detector(dict_name="DICT_6X6_100"):
    # 1. getattr: Lệnh này lấy cái chuỗi chữ "DICT_6X6_100" (được truyền vào) 
    # và tìm trong thư viện cv2.aruco xem mã ID của bộ marker này là bao nhiêu.
    dict_id = getattr(cv2.aruco, dict_name)
    # =====================================================================
    # LƯU Ý VỀ LỆNH GETATTR:
    # Lệnh này KHÔNG PHẢI dùng để đếm số lượng ID. Nhiệm vụ của nó là 
    # biến một "chuỗi văn bản" thành một "thuộc tính" có thật trong thư viện.
    # 
    # - cv2.aruco: Thư viện gốc chứa các biến quy ước (VD: cv2.aruco.DICT_6X6_100)
    # - dict_name: Chuỗi chữ truyền vào (VD: "DICT_6X6_100")
    # 
    # Lệnh này sẽ chui vào thư viện cv2.aruco, tìm biến có tên y hệt cái chuỗi kia, 
    # rồi lôi cái "Mã số quy ước nội bộ" của bộ từ điển đó ra gán cho dict_id.
    # Có cái mã số này, chương trình mới biết đường lôi đúng bộ 6x6 ra dùng.
    # =====================================================================
    
    # 2. getPredefinedDictionary: Tải bộ "từ điển" mẫu. Bộ này chứa khuôn mẫu 
    # (pattern đen trắng) của 100 cái marker loại 6x6 để lát nữa mang ra đối chiếu.
    aruco_dict = cv2.aruco.getPredefinedDictionary(dict_id)
    
    # 3. DetectorParameters: Tạo một tập hợp các thông số mặc định cho thuật toán 
    # nhận diện (ví dụ như ngưỡng sáng tối, độ phân giải viền...).
    detector_params = cv2.aruco.DetectorParameters()
    
    # 4. ArucoDetector: Đóng gói "từ điển" và "thông số" lại thành một đối tượng detector.
    # Chương trình chính sẽ gọi đối tượng này liên tục ở tốc độ 60 FPS để tìm marker.
    detector = cv2.aruco.ArucoDetector(aruco_dict, detector_params)
    # Lệnh này đóng vai trò như việc "Lắp ráp và khởi động một cỗ máy quét chuyên dụng".
    #
    # Cấu tạo chi tiết:
    # 1. cv2.aruco.ArucoDetector: 
    #    Đây là một "bản thiết kế" (Class) được OpenCV tạo ra ở các phiên bản mới.
    #
    # 2. Đầu vào (Inputs): Để lắp ráp cỗ máy quét này, ta nạp cho nó 2 dữ liệu:
    #    - aruco_dict ("Bộ não"): Chứa nhận dạng của 100 cái marker 6x6. 
    #      (Giúp máy quét biết nó ĐANG TÌM CÁI GÌ).
    #    - detector_params ("Kính lúp"): Chứa các cài đặt về thuật toán như 
    #      ngưỡng sáng tối, độ lọc nhiễu viền. (Giúp máy quét biết PHẢI TÌM NHƯ THẾ NÀO).
    #
    # 3. Biến "detector":
    #    Là sản phẩm cuối cùng - một "Đối tượng" (Object) máy quét đã nạp đạn 
    #    đầy đủ, chỉ chờ bóp cò.
    #
    # ĐIỂM ĂN TIỀN (Tối ưu CPU cho Pi 4):
    # Trước đây, ở các bản OpenCV cũ, mỗi khi bốc 1 khung hình ra phân tích, ta lại 
    # phải nhét cái "từ điển" và "cài đặt" này vào lại hàm quét, làm CPU phải đọc 
    # lại biến liên tục. 
    # Bây giờ, ta "đóng gói" (Object-Oriented) tất cả lại 1 lần duy nhất ở đây. 
    # Khi xuống vòng lặp while ở hàm main (chạy ở tốc độ siêu cao 60 FPS), 
    # chỉ việc gọi nhẹ nhàng: "corners, ids, _ = detector.detectMarkers(frame)"

    
    return detector

# =====================================================================
# HÀM 2: ƯỚC LƯỢNG VỊ TRÍ VÀ TƯ THẾ 3D CỦA MARKER (solvePnP)
# Mục đích: Từ cái ảnh 2D, dùng toán học để tính ra vật thể đang nằm ở 
# tọa độ X, Y, Z nào và nghiêng bao nhiêu độ ngoài không gian thực.
# =====================================================================
def estimate_pose_single_marker(corner, marker_length, camera_matrix, dist_coeffs):
    # 1. pts_2d: "corner" là tọa độ pixel của 4 góc marker tìm được trên ảnh.
    # Lệnh này nắn nó lại thành một ma trận chuẩn 4 hàng x 2 cột (chứa tọa độ u, v).
    pts_2d = np.array(corner, dtype=np.float32).reshape(4, 2)
    
    # 2. Xây dựng tọa độ 3D ảo của chính cái marker đó ngoài đời thực.
    # Coi tâm của marker là gốc tọa độ (0, 0, 0), từ đó suy ra 4 góc:
    half = marker_length / 2.0
    obj_pts = np.array(
        [
            [-half, half, 0],   # Góc trên trái
            [half, half, 0],    # Góc trên phải
            [half, -half, 0],   # Góc dưới phải
            [-half, -half, 0]   # Góc dưới trái
        ],
        dtype=np.float32,
    )
    
    # 3. cv2.solvePnP (Perspective-n-Point): Thuật toán đỉnh cao của OpenCV.
    # Nó lấy tọa độ thật 3D (obj_pts) đối chiếu với tọa độ pixel (pts_2d), 
    # kết hợp cùng thông số méo kính (camera_matrix, dist_coeffs) đã load từ file .npy.
    # Cờ SOLVEPNP_IPPE_SQUARE giúp giải phương trình cực nhanh cho các vật hình vuông.
    success, rvec, tvec = cv2.solvePnP(
        obj_pts,
        pts_2d,
        camera_matrix,
        dist_coeffs,
        flags=cv2.SOLVEPNP_IPPE_SQUARE,
    )
    # về cơ bản hàm SolvePnP có thể coi là con của hàm calibrateCamera vì cả 2 đều dựa trên cách thử và sai
    
    # Kết quả trả về:
    # - success: True nếu tính toán thành công.
    # - rvec (Rotation Vector): Cho biết marker bị nghiêng, lật thế nào so với ống kính.
    # - tvec (Translation Vector): Khoảng cách thực tế X, Y, Z từ camera đến tâm marker.
    return success, rvec, tvec

# =====================================================================
# HÀM 3: LỌC NHIỄU EMA (Exponential Moving Average)
# Mục đích: Chống "rung rật" (jitter) cho robot khi nhận lệnh tọa độ.
# =====================================================================
def ema_update(prev_value, new_value, alpha=1.0):
    # Do cảm biến camera luôn có nhiễu điện từ và rung động vật lý, tọa độ 
    # tvec/rvec tính ra sẽ bị nhảy múa liên tục vài milimet giữa các khung hình.
    
    # Nếu là khung hình đầu tiên (chưa có giá trị cũ), lấy luôn giá trị mới.
    if prev_value is None:
        return new_value
        
    # Công thức lọc: Lấy một phần (alpha) của giá trị mới cộng với 
    # phần còn lại (1 - alpha) của giá trị cũ.
    # Ví dụ hệ số SMOOTH_ALPHA = 0.8: Hệ thống sẽ tin tưởng 80% vào tọa độ mới, 
    # nhưng giữ lại 20% "quán tính" của tọa độ cũ. Việc này làm mượt các gai nhiễu,
    # giúp lệnh TCP gửi xuống cho vi điều khiển ổn định, động cơ chạy êm hơn.
    return alpha * new_value + (1.0 - alpha) * prev_value