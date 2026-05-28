"""
pid.py
======

Cài đặt bộ điều khiển PID dạng rời rạc dùng cho:
- điều khiển tốc độ bánh trái / bánh phải,
- điều khiển quay tại chỗ (spin align),
- hoặc bất kỳ tín hiệu lỗi nào cần đưa về 0.

Điểm đáng chú ý của phiên bản này:
- có giới hạn đầu ra,
- có giới hạn tích phân để chống windup,
- có lọc đạo hàm để giảm nhiễu,
- hỗ trợ feedforward `u_ff`.
"""


def clamp(x, lo, hi):
    """Giới hạn giá trị `x` trong khoảng [lo, hi]."""
    if x < lo:
        return lo
    if x > hi:
        return hi
    return x


class PID:
    """
    Bộ điều khiển PID rời rạc.

    Tham số:
    - kp, ki, kd:
        Hệ số cho 3 thành phần:
        * P (Proportional): phản ứng theo lỗi hiện tại
        * I (Integral): tích lũy lỗi theo thời gian để khử lệch tĩnh
        * D (Derivative): phản ứng theo tốc độ thay đổi của lỗi

    - out_min, out_max:
        Giới hạn đầu ra cuối cùng. Ví dụ khi điều khiển PWM chuẩn hóa thì
        thường dùng [-1.0, 1.0].

    - i_min, i_max:
        Giới hạn riêng cho thành phần tích phân. Điều này cực kỳ quan trọng để
        tránh hiện tượng "windup" khi hệ bão hòa lâu.

    - d_alpha:
        Hệ số lọc thông thấp cho thành phần đạo hàm.
        Giá trị càng gần 1.0 -> lọc càng mạnh nhưng phản ứng chậm hơn.
    """

    def __init__(self, kp, ki, kd,
                 out_min=-1.0, out_max=1.0,
                 i_min=-0.35, i_max=0.35,
                 d_alpha=0.7):
        self.kp = kp
        self.ki = ki
        self.kd = kd

        self.out_min = out_min
        self.out_max = out_max
        self.i_min = i_min
        self.i_max = i_max
        self.d_alpha = d_alpha

        # Thành phần tích phân hiện tại.
        self.i_term = 0.0

        # Lưu lỗi lần trước để tính đạo hàm.
        self.prev_error = 0.0

        # Đạo hàm đã qua lọc để giảm rung do nhiễu / dt nhỏ.
        self.d_filt = 0.0

        # Đánh dấu lần cập nhật đầu tiên để không tính đạo hàm sai.
        self.first_update = True

    def reset(self):
        """
        Đưa bộ PID về trạng thái ban đầu.

        Cần gọi khi:
        - mới khởi động hệ,
        - đổi mode điều khiển,
        - muốn xóa lịch sử tích phân và đạo hàm cũ.

        Nếu không reset khi đổi mode, bộ điều khiển có thể mang theo "ký ức"
        của trạng thái cũ và gây giật / lệch lệnh.
        """
        self.i_term = 0.0
        self.prev_error = 0.0
        self.d_filt = 0.0
        self.first_update = True

    def update(self, error, dt, u_ff=0.0):
        """
        Cập nhật PID cho một bước thời gian.

        Tham số:
        - error : sai số hiện tại
        - dt    : thời gian giữa 2 lần cập nhật
        - u_ff  : thành phần feedforward, tức lệnh ước lượng trước
                  dựa trên mô hình / kinh nghiệm

        Kết quả:
        - trả về tín hiệu điều khiển đã được giới hạn

        Cách hoạt động:
        1. Tính đạo hàm của lỗi
        2. Lọc đạo hàm
        3. Tạo P, I-candidate, D
        4. Kiểm tra bão hòa để quyết định có cho tích phân cập nhật hay không
        5. Cộng với feedforward để ra lệnh cuối
        """
        # Nếu dt không hợp lệ thì không nên tính đạo hàm / tích phân.
        if dt <= 0.0:
            return clamp(u_ff, self.out_min, self.out_max)

        # Lần đầu tiên chưa có lịch sử prev_error, nên đặt đạo hàm = 0
        # để tránh xung rất lớn.
        if self.first_update:
            d_raw = 0.0
            self.first_update = False
        else:
            d_raw = (error - self.prev_error) / dt

        # Lọc đạo hàm theo bộ lọc bậc 1:
        # d_filt mới = alpha * d_filt cũ + (1-alpha) * d_raw
        self.d_filt = self.d_alpha * self.d_filt + (1.0 - self.d_alpha) * d_raw

        p_term = self.kp * error
        d_term = self.kd * self.d_filt

        # Tính thử thành phần tích phân mới.
        i_candidate = self.i_term + self.ki * error * dt
        i_candidate = clamp(i_candidate, self.i_min, self.i_max)

        # u_unsat = đầu ra nếu chưa giới hạn.
        u_unsat = u_ff + p_term + d_term + i_candidate

        # u_sat = đầu ra sau khi ép vào ngưỡng cho phép.
        u_sat = clamp(u_unsat, self.out_min, self.out_max)

        # Anti-windup:
        # Chỉ cho tích phân tăng tiếp khi:
        # 1) hệ chưa bão hòa, hoặc
        # 2) đang bão hòa nhưng error có xu hướng kéo hệ quay lại vùng hợp lệ
        allow_integrate = False
        if u_unsat == u_sat:
            allow_integrate = True
        elif u_unsat > self.out_max and error < 0.0:
            allow_integrate = True
        elif u_unsat < self.out_min and error > 0.0:
            allow_integrate = True

        if allow_integrate:
            self.i_term = i_candidate

        # Đầu ra thật sự dùng thành phần tích phân đã được chấp nhận.
        u = u_ff + p_term + d_term + self.i_term
        u = clamp(u, self.out_min, self.out_max)

        # Lưu lỗi hiện tại cho lần sau.
        self.prev_error = error
        return u
