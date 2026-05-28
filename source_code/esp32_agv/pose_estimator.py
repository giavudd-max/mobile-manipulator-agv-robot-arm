"""
pose_estimator.py
=================

Bộ ước lượng tư thế (pose) cho robot vi sai:
- x, y      : vị trí trên mặt phẳng
- theta     : góc hướng robot
- vL, vR    : vận tốc tuyến tính của bánh trái / phải
- omegaL/R  : vận tốc góc của bánh

Nguồn dữ liệu:
- encoder trái / phải -> quãng đường từng bánh
- gyro trục z         -> tốc độ quay quanh trục đứng

Ý tưởng chính:
- Encoder rất tốt để đo quãng đường bánh đi được
- Gyro tốt để đo tốc độ quay ngắn hạn
- Kết hợp 2 nguồn sẽ ổn định hơn dùng riêng lẻ
"""

import math


def wrap_pi(a):
    """
    Chuẩn hóa góc về khoảng [-pi, pi].

    File này tự định nghĩa lại `wrap_pi` để dùng độc lập, không phụ thuộc file khác.
    """
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class PoseEstimator:
    """
    Bộ ước lượng pose cho robot differential drive.

    Tham số cấu hình:
    - ticks_per_rev_left/right:
        số count encoder trên 1 vòng bánh
    - wheel_radius:
        bán kính bánh xe (m)
    - track_width:
        khoảng cách 2 bánh (m)
    - beta:
        hệ số trộn giữa gyro và encoder cho góc
        * beta nhỏ  -> tin gyro nhiều hơn
        * beta lớn  -> kéo góc về encoder mạnh hơn
    - vel_alpha:
        hệ số lọc mượt vận tốc bánh
    """

    def __init__(self,
                 ticks_per_rev_left,
                 ticks_per_rev_right,
                 wheel_radius,
                 track_width,
                 beta=0.05,
                 vel_alpha=0.8):
        self.ticks_per_rev_left = ticks_per_rev_left
        self.ticks_per_rev_right = ticks_per_rev_right
        self.wheel_radius = wheel_radius
        self.track_width = track_width
        self.beta = beta
        self.vel_alpha = vel_alpha

        # Pose hiện tại
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        # Vận tốc bánh đã lọc
        self.vL = 0.0
        self.vR = 0.0
        self.omegaL = 0.0
        self.omegaR = 0.0

        # Count lần trước để tính delta count.
        self.prev_count_left = None
        self.prev_count_right = None

        # Các biến trung gian lưu cho debug / log.
        self.dL = 0.0
        self.dR = 0.0
        self.ds = 0.0
        self.dtheta_enc = 0.0
        self.gz_rad_s = 0.0

    def reset_pose(self, x=0.0, y=0.0, theta=0.0):
        """Reset vị trí và hướng robot."""
        self.x = x
        self.y = y
        self.theta = wrap_pi(theta)

    def reset_velocity(self):
        """Reset toàn bộ vận tốc ước lượng về 0."""
        self.vL = 0.0
        self.vR = 0.0
        self.omegaL = 0.0
        self.omegaR = 0.0

    def reset_counts(self, count_left, count_right):
        """
        Đồng bộ bộ ước lượng với count encoder hiện tại.

        Hàm này không tự đặt về 0 mà chỉ nói rằng:
        "Từ giờ trở đi, đây là mốc count bắt đầu."
        """
        self.prev_count_left = count_left
        self.prev_count_right = count_right

    def reset_all(self, count_left=0, count_right=0, x=0.0, y=0.0, theta=0.0):
        """
        Reset toàn bộ trạng thái estimator.

        Dùng khi:
        - bắt đầu chạy mới,
        - vừa đặt lại robot ở vị trí gốc,
        - cần khởi tạo lại hoàn toàn.
        """
        self.reset_pose(x, y, theta)
        self.reset_velocity()
        self.reset_counts(count_left, count_right)

        self.dL = 0.0
        self.dR = 0.0
        self.ds = 0.0
        self.dtheta_enc = 0.0
        self.gz_rad_s = 0.0

    def counts_to_distance_left(self, delta_count):
        """
        Đổi delta count encoder trái sang quãng đường bánh trái đã đi (m).
        """
        return (delta_count * 2.0 * math.pi * self.wheel_radius) / self.ticks_per_rev_left

    def counts_to_distance_right(self, delta_count):
        """
        Đổi delta count encoder phải sang quãng đường bánh phải đã đi (m).
        """
        return (delta_count * 2.0 * math.pi * self.wheel_radius) / self.ticks_per_rev_right

    def get_pose(self):
        """Trả về bộ ba (x, y, theta)."""
        return self.x, self.y, self.theta

    def update(self, count_left_now, count_right_now, gz_deg_s, dt):
        """
        Cập nhật pose từ encoder và gyro.

        Tham số:
        - count_left_now, count_right_now: count encoder hiện tại
        - gz_deg_s: vận tốc góc quanh trục z từ gyro (deg/s)
        - dt      : chu kỳ cập nhật (s)

        Ý tưởng các bước:
        1. Tính delta count 2 bánh
        2. Đổi sang quãng đường dL, dR
        3. Tính vận tốc bánh rồi lọc mượt
        4. Tích phân gyro để ra góc theo IMU
        5. Tính góc theo encoder
        6. Trộn 2 góc để ra theta_new
        7. Dùng quãng đường trung bình để cập nhật x, y
        """
        # Nếu đây là lần đầu chạy, chỉ đồng bộ count và thoát.
        if self.prev_count_left is None or self.prev_count_right is None:
            self.prev_count_left = count_left_now
            self.prev_count_right = count_right_now
            self.gz_rad_s = math.radians(gz_deg_s)
            return

        if dt <= 0.0:
            return

        # Delta count trong chu kỳ vừa qua.
        delta_left = count_left_now - self.prev_count_left
        delta_right = count_right_now - self.prev_count_right

        # Cập nhật mốc count cho lần sau.
        self.prev_count_left = count_left_now
        self.prev_count_right = count_right_now

        # Đổi sang quãng đường thật mỗi bánh đi được.
        self.dL = self.counts_to_distance_left(delta_left)
        self.dR = self.counts_to_distance_right(delta_right)

        # Vận tốc góc bánh và vận tốc tuyến tính bánh (giá trị thô).
        omegaL_raw = (self.dL / self.wheel_radius) / dt
        omegaR_raw = (self.dR / self.wheel_radius) / dt
        vL_raw = self.dL / dt
        vR_raw = self.dR / dt

        # Lọc mượt vận tốc để dùng cho điều khiển ổn định hơn.
        a = self.vel_alpha
        self.omegaL = a * self.omegaL + (1.0 - a) * omegaL_raw
        self.omegaR = a * self.omegaR + (1.0 - a) * omegaR_raw
        self.vL = a * self.vL + (1.0 - a) * vL_raw
        self.vR = a * self.vR + (1.0 - a) * vR_raw

        theta_old = self.theta

        # Góc theo gyro:
        # theta_gyro = theta cũ + tích phân vận tốc góc IMU
        self.gz_rad_s = math.radians(gz_deg_s)
        theta_gyro = wrap_pi(theta_old + self.gz_rad_s * dt)

        # Góc theo encoder:
        # robot vi sai có:
        # dtheta = (dR - dL) / track_width
        self.dtheta_enc = (self.dR - self.dL) / self.track_width
        theta_enc = wrap_pi(theta_old + self.dtheta_enc)

        # Trộn 2 nguồn:
        # - theta_gyro làm nền
        # - encoder kéo chỉnh lại một phần để giảm trôi
        theta_new = theta_gyro + self.beta * wrap_pi(theta_enc - theta_gyro)
        theta_new = wrap_pi(theta_new)

        # Quãng đường tâm robot đi được xấp xỉ bằng trung bình 2 bánh.
        self.ds = 0.5 * (self.dL + self.dR)

        # Dùng góc giữa chu kỳ để tích phân vị trí chính xác hơn một chút.
        dtheta_fused = wrap_pi(theta_new - theta_old)
        theta_mid = wrap_pi(theta_old + 0.5 * dtheta_fused)

        self.x += self.ds * math.cos(theta_mid)
        self.y += self.ds * math.sin(theta_mid)
        self.theta = theta_new
