"""
encoder.py
==========

Đọc encoder quadrature bằng ngắt trên cả 2 kênh A/B.

Encoder quadrature tạo ra 2 tín hiệu lệch pha:
- kênh A
- kênh B

Nhờ quan hệ lệch pha này, ta biết được:
1. bánh đang quay bao nhiêu xung
2. bánh quay theo chiều nào

File này dùng bảng tra `QDEC` để giải mã trạng thái chuyển tiếp rất nhanh,
phù hợp cho vi điều khiển.
"""

from machine import Pin
import machine


# Bảng giải mã quadrature.
#
# Ý tưởng:
# - old_state và new_state mỗi cái gồm 2 bit (A, B)
# - ghép lại thành chỉ số 4 bit để tra bảng
# - giá trị trả về là:
#     +1 : tăng count
#     -1 : giảm count
#      0 : trạng thái không hợp lệ / không đổi
#
# Thứ tự cột / hàng được ghi chú như sau:
#   old_state: 00, 01, 10, 11
#   new_state: 00, 01, 10, 11
QDEC = (
   # 00  01  10  11      old lần lượt là 00/01/10/11
    0,  1, -1,  0,  # new = 00
   -1,  0,  0,  1,  # new = 01
    1,  0,  0, -1,  # new = 10
    0, -1,  1,  0   # new = 11
)


class Encoder:
    """
    Lớp đọc encoder tăng/giảm count bằng ngắt.

    Tham số:
    - pin_a, pin_b: 2 chân tín hiệu encoder
    - invert      : đảo dấu count nếu chiều lắp encoder ngược với quy ước

    """

    def __init__(self, pin_a, pin_b, invert=False):
        self.a = Pin(pin_a, Pin.IN, Pin.PULL_UP)
        self.b = Pin(pin_b, Pin.IN, Pin.PULL_UP)

        # Tổng số count hiện tại của encoder.
        self.count = 0

        # Nếu cần đảo chiều, mọi cập nhật count sẽ nhân với -1.
        self.sign = -1 if invert else 1

        # Trạng thái 2 bit ban đầu của encoder:
        # bit cao = A, bit thấp = B
        self.old_state = (self.a.value() << 1) | self.b.value()

        # Gắn ngắt cho cả cạnh lên và cạnh xuống ở cả 2 kênh.
        # Cách này cho độ phân giải cao hơn vì mọi chuyển trạng thái đều được bắt.
        self.a.irq(handler=self._irq, trigger=Pin.IRQ_RISING | Pin.IRQ_FALLING)
        self.b.irq(handler=self._irq, trigger=Pin.IRQ_RISING | Pin.IRQ_FALLING)

    def _irq(self, pin):
        """
        Hàm ngắt được gọi mỗi khi A hoặc B đổi trạng thái.

        Quy trình:
        1. Đọc trạng thái mới của 2 kênh
        2. Ghép với trạng thái cũ thành chỉ số tra bảng
        3. Cộng/trừ count theo kết quả bảng QDEC
        4. Cập nhật old_state

        Hàm này cần thật ngắn gọn vì chạy trong ngắt.
        """
        new_state = (self.a.value() << 1) | self.b.value()

        # Chỉ số tra bảng 4 bit:
        #   2 bit cao  = new_state
        #   2 bit thấp = old_state
        vi_tri = (new_state << 2) | self.old_state

        self.count += self.sign * QDEC[vi_tri]
        self.old_state = new_state

    def read_count(self):
        """
        Đọc count hiện tại một cách an toàn.

        Vì `self.count` có thể đang bị thay đổi bởi ngắt tại đúng thời điểm đọc,
        nên ta tạm thời khóa ngắt, copy giá trị ra biến cục bộ, rồi mở ngắt lại.

        """
        irq_state = machine.disable_irq()
        c = self.count
        machine.enable_irq(irq_state)
        return c

    def reset(self):
        """
        Reset count encoder về 0 và đồng bộ lại trạng thái A/B hiện tại.

        Đồng bộ lại `old_state` là rất quan trọng.
        Nếu chỉ đặt count = 0 mà không cập nhật old_state, lần ngắt kế tiếp có thể
        giải mã sai do đang so sánh với trạng thái cũ không còn phù hợp.
        """
        irq_state = machine.disable_irq()
        self.count = 0
        self.old_state = (self.a.value() << 1) | self.b.value()
        machine.enable_irq(irq_state)
