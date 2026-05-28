
"""
imu.py
======

Driver đơn giản cho cảm biến MPU6050 dùng I2C.

File này đang tập trung vào các dữ liệu cần cho robot:
- gia tốc kế (ax, ay, az)
- con quay hồi chuyển (gx, gy, gz)

Trong project hiện tại, dữ liệu quan trọng nhất là `gz` vì nó thể hiện vận tốc
góc quay quanh trục z, dùng để cập nhật hướng quay của robot.
"""

from machine import Pin, I2C
import time
import math


class MPU6050:
    """
    Lớp giao tiếp với MPU6050.

    Tham số:
    - i2c    : đối tượng I2C đã được tạo sẵn
    - address: địa chỉ I2C của MPU6050, mặc định là 0x68

    Biến đáng chú ý:
    - gz_bias: độ lệch (bias) của gyro trục z.
               Giá trị này cần được calibrate khi xe đứng yên, nếu không góc sẽ
               bị trôi dần theo thời gian.
    """

    def __init__(self, i2c, address=0x68):
        self.i2c = i2c
        self.address = address
        self.gz_bias = 0.0
        self.init_sensor()

    def _write_8_bit(self, register, value):
        """
        Ghi 1 byte vào một thanh ghi của MPU6050.

        `value & 0xFF` đảm bảo chỉ lấy đúng 8 bit thấp.
        """
        self.i2c.writeto_mem(self.address, register, bytes([value & 0xFF]))

    def _read(self, register, n=1):
        """Đọc `n` byte từ thanh ghi `register`."""
        return self.i2c.readfrom_mem(self.address, register, n)

    def taoSocoDau_16bit(self, high, low):
        """
        Ghép 2 byte (high, low) thành số nguyên 16-bit có dấu.

        MPU6050 trả dữ liệu thô theo dạng:
        - byte cao
        - byte thấp

        Sau khi ghép:
        - nếu bit dấu = 1 (0x8000), số đó là âm theo bù 2
        - cần đổi về số âm Python tương ứng

        Ví dụ:
        - 0x0001 -> 1
        - 0xFFFF -> -1
        """
        v = (high << 8) | low
        if v & 0x8000:
            return v - 65536
        return v

    def init_sensor(self):
        """
        Khởi tạo MPU6050.

        Các bước:
        1. Đọc WHO_AM_I để kiểm tra cảm biến có phản hồi không
        2. Đánh thức chip khỏi chế độ sleep
        3. Thiết lập DLPF
        4. Chọn thang đo gyro
        5. Chọn thang đo accelerometer

        Cấu hình hiện tại:
        - Gyro  : +-250 deg/s  -> hệ số chia 131.0
        - Accel : +-2 g        -> hệ số chia 16384.0

        Đây là các thang đo có độ nhạy cao, phù hợp khi robot không quay quá nhanh.
        """
        who = self._read(0x75, 1)[0]
        print("Who am i =", who)

        # 0x6B = PWR_MGMT_1
        # ghi 0x00 để đánh thức cảm biến.
        self._write_8_bit(0x6B, 0x00)
        time.sleep_ms(100)

        # 0x1A = CONFIG     -> DLPF
        # 0x1B = GYRO_CONFIG
        # 0x1C = ACCEL_CONFIG
        self._write_8_bit(0x1A, 0x03)
        self._write_8_bit(0x1B, 0x00)  # +-250 dps
        self._write_8_bit(0x1C, 0x00)  # +-2g

    def read_all(self):
        """
        Đọc toàn bộ block dữ liệu cảm biến và trả về:
            ax, ay, az, gx, gy, gz

        Block bắt đầu từ thanh ghi 0x3B gồm 14 byte:
        - accel X/Y/Z
        - temperature
        - gyro X/Y/Z

        Ở đây temperature đang bị bỏ qua vì project chưa dùng đến.

        Chú ý đơn vị sau khi scale:
        - ax, ay, az: đơn vị g
        - gx, gy, gz: đơn vị deg/s

        Riêng `gz` sẽ được trừ `gz_bias` để giảm trôi góc.
        """
        b = self._read(0x3B, 14)

        ax = self.taoSocoDau_16bit(b[0], b[1]) / 16384.0
        ay = self.taoSocoDau_16bit(b[2], b[3]) / 16384.0
        az = self.taoSocoDau_16bit(b[4], b[5]) / 16384.0

        # b[6], b[7] là nhiệt độ, hiện chưa sử dụng.

        gx = self.taoSocoDau_16bit(b[8], b[9]) / 131.0
        gy = self.taoSocoDau_16bit(b[10], b[11]) / 131.0
        gz = self.taoSocoDau_16bit(b[12], b[13]) / 131.0 - self.gz_bias

        return ax, ay, az, gx, gy, gz

    def calibrate_gz_bias(self, samples=500):
        """
        Calibrate bias cho gyro trục z.

        Cách làm:
        - để xe đứng yên hoàn toàn
        - đọc `gz` nhiều lần
        - lấy trung bình làm độ lệch tĩnh

        Sau này mỗi lần đọc sẽ trừ đi bias đó.

        Vì sao cần?
        - Con quay luôn có sai lệch offset nhỏ.
        - Nếu tích phân trực tiếp giá trị này theo thời gian, robot dù đứng yên
          vẫn có thể bị "quay ảo" trên ước lượng góc.
        """
        print("Đang calibrate không động vào xe")
        s = 0.0
        for _ in range(samples):
            _, _, _, _, _, gz = self.read_all()
            s += gz
            time.sleep_ms(2)
        self.gz_bias = s / samples
        print("Da calibrate xong, gz_bias =", self.gz_bias)
