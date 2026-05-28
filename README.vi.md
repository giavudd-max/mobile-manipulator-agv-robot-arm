# Mobile Manipulator AGV + Tay Gắp Robot

Dự án **Mobile Manipulator** gồm xe AGV, tay gắp robot, Raspberry Pi 4, ESP32, Raspberry Pi Pico W và camera Pi. Hệ thống nhận nhiệm vụ từ GUI laptop, lập kế hoạch đường đi tránh vật cản bằng UCS, điều khiển AGV bám đường, nhận dạng ArUco bằng camera và điều khiển tay gắp để gắp/thả vật.

README chính bằng tiếng Anh nằm ở [`README.md`](README.md), phù hợp hơn khi public repo cho nhà tuyển dụng.

## Tính năng chính

- GUI laptop để chọn điểm START, GẮP, THẢ, VỀ và đặt vật cản.
- Lập kế hoạch đường đi bằng UCS.
- Điều khiển AGV bằng Pure Pursuit.
- Điều khiển tốc độ bánh bằng PID.
- Ước lượng odometry bằng encoder và IMU.
- Nhận dạng marker ArUco bằng OpenCV.
- Hiệu chỉnh camera bằng ChArUco.
- Raspberry Pi 4 điều phối trung tâm.
- ESP32 điều khiển xe AGV.
- Pico W điều khiển tay gắp.
- Giao tiếp WebSocket, USB Serial và TCP.

## Cấu trúc chính

```text
docs/              Tài liệu, báo cáo, setup, demo video
source_code/       Mã nguồn GUI, Pi4, ESP32, Pico W
hardware_design/   Thiết kế cơ khí, mạch, sơ đồ dây, BOM
assets/images/     Ảnh dùng cho README
scripts/           Script kiểm tra trước khi push
```

## Lưu ý trước khi public

Không commit:

- Mật khẩu WiFi
- File `secrets.py`
- File `.env`
- File `config.local.py`
- Ảnh calibration thô quá nặng
- File riêng tư không liên quan đến project

Chạy kiểm tra nhanh:

```bash
python scripts/check_secrets.py
```
