# Setup Guide

## Laptop

Create a virtual environment:

```bash
python -m venv .venv
```

Activate it on Windows:

```bash
.venv\Scripts\activate
```

Activate it on Linux/macOS:

```bash
source .venv/bin/activate
```

Install dependencies:

```bash
pip install -r requirements-laptop.txt
```

Run the GUI:

```bash
cd gui_laptop
python main_gui.py
```

## Raspberry Pi 4

Install system dependencies:

```bash
sudo apt update
sudo apt install python3-picamera2
```

Install Python dependencies:

```bash
pip install -r requirements-pi4.txt
```

Run the master program:

```bash
cd pi4_master
python master_pi4.py
```

## Camera Calibration

Generate the ChArUco board:

```bash
cd pi4_master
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

## Firmware

Use Thonny, ampy, mpremote, or another MicroPython tool to upload files to ESP32 and Pico W.
