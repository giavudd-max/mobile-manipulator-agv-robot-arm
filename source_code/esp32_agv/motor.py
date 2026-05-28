"""
motor.py
========

File điều khiển động cơ DC thông qua:
- 2 chân chiều quay (IN1, IN2)
- 1 chân PWM để điều khiển độ mạnh

Đầu vào của lớp Motor là `u` trong khoảng [-1.0, 1.0]:
- u > 0  : quay theo chiều thuận
- u < 0  : quay theo chiều ngược
- u = 0  : dừng

Cách chuẩn hóa kiểu này rất tiện vì bên trên (PID / điều khiển quỹ đạo)
không cần biết chi tiết phần cứng.
"""

from machine import Pin, PWM


def clamp(x, low, high):
    """Giới hạn giá trị `x` trong đoạn [low, high]."""
    if x < low:
        return low
    elif x > high:
        return high
    return x


class Motor:
    """
    Lớp bọc phần cứng cho một động cơ.

    Tham số:
    - pin_in1, pin_in2: chân điều khiển chiều quay
    - pin_pwm         : chân PWM điều khiển công suất
    - invert          : đảo chiều logic nếu motor gắn ngược cơ khí / dây ngược
    - tan_so          : tần số PWM, mặc định 20 kHz

    Dùng `invert=True` rất hữu ích khi 2 bánh trái/phải lắp đối xứng nhau.
    Khi đó ta vẫn có thể giữ quy ước:
    - tốc độ dương = xe tiến
    mà không phải sửa toàn bộ công thức bên trên.
    """

    def __init__(self, pin_in1, pin_in2, pin_pwm, invert=False, tan_so=20000):
        self.in1 = Pin(pin_in1, Pin.OUT)
        self.in2 = Pin(pin_in2, Pin.OUT)
        self.pwm = PWM(Pin(pin_pwm), freq=tan_so, duty_u16=0)
        self.invert = invert

        # Khi vừa khởi tạo, luôn cho motor ở trạng thái an toàn.
        self.stop()

    def stop(self):
        """
        Dừng động cơ hoàn toàn.

        Ở đây code đưa:
        - IN1 = OFF
        - IN2 = OFF
        - PWM = 0

        Nghĩa là ngắt lực điều khiển. Tùy mạch công suất, cách này thường là
        dạng coast hoặc stop an toàn.
        """
        self.in1.off()
        self.in2.off()
        self.pwm.duty_u16(0)

    def run_set(self, u):
        """
        Chạy động cơ theo lệnh chuẩn hóa `u` trong khoảng [-1.0, 1.0].

        Quy trình:
        1. Giới hạn `u`
        2. Nếu motor bị đảo chiều logic thì đổi dấu
        3. Nếu rất gần 0 thì dừng hẳn
        4. Chuyển |u| thành duty PWM 16-bit
        5. Gạt chân IN1/IN2 theo chiều mong muốn
        """
        u = clamp(u, -1.0, 1.0)

        # Đảo chiều điều khiển nếu phần cứng bánh này lắp ngược.
        if self.invert:
            u = -u

        # Nếu biên độ quá nhỏ thì coi như dừng để tránh rung / hú nhẹ.
        if abs(u) < 1e-6:
            self.stop()
            return

        # duty_u16 nhận giá trị từ 0 đến 65535.
        duty = int(abs(u) * 65535)

        if u > 0:
            # Quay thuận
            self.in1.on()
            self.in2.off()
            self.pwm.duty_u16(duty)
        else:
            # Quay ngược
            self.in1.off()
            self.in2.on()
            self.pwm.duty_u16(duty)
