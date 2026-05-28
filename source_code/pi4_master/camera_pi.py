import time
import cv2
from picamera2 import Picamera2


def rotate_frame(frame_rgb, rotation):
    """
    Hàm này dùng để xoay khung hình (frame) nhận được từ camera.
    Tùy thuộc vào thông số `rotation`, nó sẽ giữ nguyên hoặc xoay 90, 180 độ.
    """
    if rotation == "NONE":
        # Không xoay, trả về khung hình gốc
        return frame_rgb
    if rotation == "CW_90":
        # Xoay 90 độ theo chiều kim đồng hồ (Clockwise)
        return cv2.rotate(frame_rgb, cv2.ROTATE_90_CLOCKWISE)
    if rotation == "CCW_90":
        # Xoay 90 độ ngược chiều kim đồng hồ (Counter-Clockwise)
        return cv2.rotate(frame_rgb, cv2.ROTATE_90_COUNTERCLOCKWISE)
    if rotation == "ROTATE_180":
        # Xoay 180 độ (lật ngược)
        return cv2.rotate(frame_rgb, cv2.ROTATE_180)
    
    # Báo lỗi nếu giá trị rotation không hợp lệ
    raise ValueError("FRAME_ROTATION is invalid: {}".format(rotation))


class CameraPi:
    """
    Lớp điều khiển module camera trên Raspberry Pi sử dụng thư viện Picamera2.
    """
    def __init__(self, kich_thuoc=(1000, 1000), frame_rate=60, rotation="NONE"):
        # Lưu kích thước chiều rộng và chiều cao của khung hình (pixels)
        self.kich_thuoc = kich_thuoc
        # Lưu tốc độ khung hình (số khung hình/giây - FPS)
        self.frame_rate = frame_rate
        # Lưu tùy chọn xoay khung hình
        self.rotation = rotation
        # Khởi tạo đối tượng Picamera2 để kết nối và điều khiển camera phần cứng
        self.camera = Picamera2()
    
    # hàm dưới dùng để tạo 1 object camera ( nghĩa là thông số camera bao gồm gì: khung hình, kích thước, màu, khay,..)
    # sau đó nạp thông số đó vô camera
    def bat_dau(self):
        """
        Cấu hình và bắt đầu quá trình thu hình (stream) từ camera.
        """
        # Cấu trúc của hàm create_preview_configuration() để cấu hình luồng (stream) từ camera:
        # - main: Luồng hình ảnh chính.
        #   + "size": Kích thước (chiều rộng, chiều cao) của khung hình.
        #   + "format": "RGB888" là định dạng 3 kênh màu (Đỏ, Xanh lá, Xanh dương), mỗi kênh 8-bit. 
        #               Đây là định dạng tối ưu để dễ dàng chuyển đổi sang mảng Numpy cho OpenCV xử lý.
        # - buffer_count=2: Buffer là vùng nhớ tạm (như một cái "khay") chứa ảnh do cảm biến vừa chụp xong.
        #                   Cấp phát 2 buffer (Double-Buffering) nghĩa là: 1 khay để camera ghi ảnh mới vào, 1 khay để phần mềm đọc ảnh ra xử lý.
        #                   Giữ số lượng này nhỏ nhất (2) thay vì lớn hơn (4, 5...) giúp loại bỏ tình trạng lưu trữ ảnh cũ, 
        #                   đảm bảo độ trễ (latency) thấp nhất để robot luôn phản ứng với hình ảnh thời gian thực (real-time).
        # - queue=False: Tắt chế độ hàng đợi. Khi phần mềm không kịp đọc khung hình, camera sẽ tự động 
        #                vứt bỏ khung hình cũ và giữ lại khung hình mới nhất, giúp nhận diện luôn là real-time.
        # - controls: Các thông số điều khiển phần cứng của cảm biến camera.
        #   + "FrameRate": Cài đặt tốc độ khung hình (FPS) cho phần cứng.
        config = self.camera.create_preview_configuration(
            # Lệnh create_preview_configuration tạo ra một "đối tượng" (object) cấu hình tối ưu 
            # cho việc lấy khung hình liên tục với độ trễ thấp (low-latency) để OpenCV xử lý.
            # "Đối tượng" config ở đây giống như một cục dữ liệu (đã được đóng gói) chứa 
            # toàn bộ các thông số kỹ thuật bên dưới:
            main={"size": self.kich_thuoc, "format": "RGB888"},
            # main: Đặt luồng ảnh chính với độ phân giải (ví dụ 1000x1000) và hệ màu RGB888. 
            # RGB888 giúp OpenCV dễ dàng chuyển sang ma trận BGR để xử lý.
            buffer_count=2,
            # buffer_count=2: Chỉ cấp phát 2 bộ nhớ đệm. Ép số buffer xuống thấp giúp 
            # hệ thống không lưu trữ các khung hình cũ gây trễ (lag) cho robot.
            queue=False,
            # queue=False: Không dùng hàng đợi. Đảm bảo mỗi khi lấy khung hình, 
            # chương trình sẽ bốc được ngay frame mới nhất hiện có trên sensor camera.
            controls={"FrameRate": self.frame_rate},
            # controls: Ép phần cứng camera chạy cố định ở tốc độ yêu cầu (ví dụ 60 FPS).
        )
        # Áp dụng cấu hình cho camera
        self.camera.configure(config)
        # self.camera.configure: Nạp đối tượng config (cục dữ liệu vừa tạo ở trên) 
        # vào phần cứng camera để nó set up đúng thông số.
        
        # Khởi động stream
        self.camera.start()
        # Dừng 1 giây để phần cứng camera kịp khởi động và tự động điều chỉnh cân bằng trắng/phơi sáng (AWB/AE)
        time.sleep(1.0)

        
    # hàm dưới dùng để lưu ảnh thành mảng numpy -> nếu cần quay thì sẽ quay -> trả về ảnh đã quay
    def doc_khung_hinh(self):
        """
        Chụp một khung hình mới nhất từ camera và trả về dạng mảng numpy RGB.
        """
        # capture_array() bốc ngay khung hình (frame) mới nhất từ cảm biến camera 
        # và nạp thẳng vào bộ nhớ RAM dưới dạng một ma trận số học (NumPy array).
        # Việc này giúp OpenCV đọc và xử lý ảnh ngay lập tức mà không bị trễ 
        # (do không phải lưu ảnh ra thẻ nhớ thành file .jpg/.png rồi mới đọc lại).
        # Biến frame_rgb sẽ hứng ma trận dữ liệu này. Các điểm ảnh bên trong 
        # đã được sắp xếp theo hệ màu RGB888 đúng như ta đã cấu hình ở phần trước.

        frame_rgb = self.camera.capture_array()
        # Sau khi có được ma trận ảnh, hàm rotate_frame sẽ xử lý xoay ảnh lại 
        # cho đúng chiều (dựa theo thông số FRAME_ROTATION) rồi mới đẩy ra ngoài 
        # cho chương trình chính dùng OpenCV nhận diện ArUco marker.

        return rotate_frame(frame_rgb, self.rotation)

    def dung(self):
        """
        Dừng hoạt động của camera một cách an toàn.
        """
        try:
            # Gửi lệnh tắt camera, giải phóng tài nguyên phần cứng
            self.camera.stop()
        except Exception:
            # Bỏ qua lỗi nếu camera đã bị đóng hoặc bị lỗi đột ngột trước đó
            pass
