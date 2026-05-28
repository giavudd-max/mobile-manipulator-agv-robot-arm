# System Architecture

## Overview

The system is divided into four main software blocks:

1. Laptop GUI
2. Raspberry Pi 4 master controller
3. ESP32 AGV controller
4. Pico W robotic arm controller

## Data Flow

```text
User
 │
 ▼
Laptop GUI
 │ WebSocket mission packet
 ▼
Raspberry Pi 4 Master
 ├── Camera frame processing
 ├── ArUco marker pose estimation
 ├── AGV mission dispatch
 └── Robotic arm command dispatch
      │
      ├── USB Serial to ESP32 AGV
      └── TCP Socket to Pico W Arm
```

## Mission Flow

1. The user selects START, PICKUP, DROP, RETURN points on the GUI.
2. The GUI computes paths using UCS.
3. The full mission is sent to Raspberry Pi 4.
4. Raspberry Pi 4 sends path commands to ESP32.
5. ESP32 controls the AGV using odometry, PID, and Pure Pursuit.
6. Raspberry Pi 4 detects ArUco markers using the camera.
7. Raspberry Pi 4 sends pickup/drop commands to Pico W.
8. Pico W controls the robotic arm and returns DONE when finished.
