# Mobile Manipulator AGV + Robotic Arm

A full-stack robotics project that integrates an **Autonomous Guided Vehicle (AGV)**, a **robotic arm**, a **Raspberry Pi 4 vision and coordination module**, an **ESP32 motor controller**, and a **Raspberry Pi Pico W arm controller**.

The system allows users to create missions from a laptop GUI, plan collision-free paths, navigate the AGV, detect ArUco markers, and perform pick-and-place tasks automatically.

> This project was developed for the course **Advanced Programming for Measurement and Control Applications**.

---

## Demo

- Demo video: [`docs/demo-video.md`](docs/demo-video.md)
- Project report: [`docs/project-report.pdf`](docs/project-report.pdf)

Recommended screenshots/GIFs:

```md
![Robot Overview](assets/images/robot-overview.jpg)
![GUI Screenshot](assets/images/gui-screenshot.png)
![ArUco Detection](assets/images/aruco-detection.png)
```

---

## Key Features

- Interactive laptop GUI for selecting **START**, **PICKUP**, **DROP**, **RETURN** points and drawing obstacles.
- Path planning using **Uniform Cost Search (UCS)** on a 2D grid map.
- AGV path tracking using **Pure Pursuit**.
- Wheel velocity control using **PID** with encoder feedback.
- Robot pose estimation using **encoder odometry** and **IMU yaw correction**.
- ArUco marker detection and pose estimation using **OpenCV**.
- Camera calibration using **ChArUco**.
- Raspberry Pi 4 central coordination for GUI, AGV, camera, and robotic arm.
- ESP32 firmware for AGV low-level motion control.
- Raspberry Pi Pico W firmware for robotic arm control.
- Communication via **WebSocket**, **USB Serial**, and **TCP Socket**.
- Safety handling for STOP, reconnect, timeout, workspace limits, and auto-home.

---

## System Architecture

```text
Laptop GUI
   │
   │ WebSocket
   ▼
Raspberry Pi 4 Master
   ├── Pi Camera + OpenCV ArUco Detection
   ├── USB Serial ─────► ESP32 AGV Controller
   └── TCP Socket ─────► Pico W Robotic Arm Controller
```

Mission flow:

1. The user creates a mission on the laptop GUI.
2. The GUI calculates collision-free paths using UCS.
3. The mission is sent to Raspberry Pi 4 through WebSocket.
4. Raspberry Pi 4 dispatches movement commands to the ESP32 AGV controller.
5. The AGV follows the planned path using Pure Pursuit and PID velocity control.
6. The camera detects ArUco markers and estimates object positions.
7. Raspberry Pi 4 sends pickup/drop coordinates to the Pico W arm controller.
8. The robotic arm performs the pick-and-place action and returns to HOME.

More details: [`docs/system-architecture.md`](docs/system-architecture.md)

---

## Hardware

| Module | Components |
|---|---|
| Main coordinator | Raspberry Pi 4 |
| Vision | Raspberry Pi Camera V2 |
| AGV controller | ESP32 DevKit V1 |
| Arm controller | Raspberry Pi Pico W |
| AGV drive | DC motors with encoders |
| Motor driver | TB6612FNG |
| Robotic arm | Nema 17 stepper motors |
| Stepper driver | TB6600 |
| Gripper | MG90S servo |

Hardware design files are stored in [`hardware_design/`](hardware_design/).

---

## Software Stack

| Part | Technology |
|---|---|
| GUI | Python, Tkinter, CustomTkinter |
| Path planning | Uniform Cost Search |
| AGV control | Pure Pursuit, PID, Odometry |
| Vision | OpenCV, ArUco, ChArUco, NumPy |
| Pi4 communication | asyncio, WebSocket, TCP, Serial |
| ESP32 firmware | MicroPython |
| Pico W firmware | MicroPython |
| Version control | Git, GitHub |

---

## Repository Structure

```text
mobile-manipulator-agv-robot-arm/
├── README.md
├── README.vi.md
├── LICENSE
├── .gitignore
├── requirements-laptop.txt
├── requirements-pi4.txt
├── config.example.py
├── secrets.example.py
├── CHANGELOG.md
│
├── docs/
│   ├── project-report.pdf
│   ├── demo-video.md
│   ├── setup.md
│   ├── hardware.md
│   └── system-architecture.md
│
├── source_code/
│   ├── gui_laptop/
│   ├── pi4_master/
│   └── firmware/
│       ├── esp32_agv/
│       └── pico_arm/
│
├── hardware_design/
│   ├── mechanical/
│   ├── electronics/
│   ├── wiring/
│   ├── bom/
│   └── photos/
│
├── assets/
│   └── images/
│
└── scripts/
    └── check_secrets.py
```

---

## Installation

### Laptop GUI

```bash
python -m venv .venv
```

Windows:

```bash
.venv\Scripts\activate
```

Linux/macOS:

```bash
source .venv/bin/activate
```

Install dependencies:

```bash
pip install -r requirements-laptop.txt
```

Run the GUI:

```bash
cd source_code/gui_laptop
python main_gui.py
```

---

### Raspberry Pi 4

Install the Pi Camera package:

```bash
sudo apt update
sudo apt install python3-picamera2
```

Install Python dependencies:

```bash
pip install -r requirements-pi4.txt
```

Run the Pi4 master program:

```bash
cd source_code/pi4_master
python master_pi4.py
```

---

## Camera Calibration

Generate the ChArUco board:

```bash
cd source_code/pi4_master
python create_charuco.py
```

Capture calibration images:

```bash
python capture_charuco_images.py
```

Run calibration:

```bash
python calibrate_charuco.py
```

The calibration process generates:

```text
camera_matrix.npy
dist_coeffs.npy
```

These files are ignored by Git because they depend on the physical camera setup.

---

## Firmware Deployment

### ESP32 AGV

Upload the files inside:

```text
source_code/firmware/esp32_agv/
```

to the ESP32 MicroPython filesystem.

The main entry file on ESP32 must be:

```text
main.py
```

If the firmware imports additional modules such as `motor.py`, `encoder.py`, `imu.py`, `pose_estimator.py`, `pid.py`, `geometry.py`, or `utils_math.py`, upload them to the ESP32 as well.

### Pico W Robotic Arm

Upload the files inside:

```text
source_code/firmware/pico_arm/
```

to the Pico W MicroPython filesystem.

The main entry file on Pico W must be:

```text
main.py
```

Do not hard-code WiFi passwords in public source code. Use a local-only `secrets.py` file and commit only `secrets.example.py`.

---

## Communication Protocol

### GUI to Raspberry Pi 4

The laptop GUI sends mission data to Raspberry Pi 4 using WebSocket.

### Raspberry Pi 4 to ESP32 AGV

Example mission command:

```text
<MISSION,pickup,90.0,x1,y1,x2,y2,...>
```

Example ESP32 responses:

```text
ODOM,x,y,yaw
DONE,mission_type
LOG,message
ERROR,message
```

### Raspberry Pi 4 to Pico W Arm

Example pick/drop commands:

```text
P,ID,x,y,z
D,ID,x,y,z
```

---

## Security Notes

Before making this repository public, make sure the following files or data are not committed:

- WiFi SSID/password
- `secrets.py`
- `.env`
- `config.local.py`
- Private IP addresses if sensitive
- Large raw calibration image folders
- Personal or unrelated files

Run the secret checker before committing:

```bash
python scripts/check_secrets.py
```

---

## Future Improvements

- Add SLAM-based localization.
- Improve dynamic obstacle avoidance.
- Add ROS 2 integration.
- Improve robotic arm calibration and repeatability.
- Add simulation and automated tests.
- Add real-time dashboard for robot status monitoring.

---

## Authors

Nguyen Huu Tuyen, Nguyen Gia Vinh, Nguyen Gia Vu  
Advanced Programming for Measurement and Control Applications
