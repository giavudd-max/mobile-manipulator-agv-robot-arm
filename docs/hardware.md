# Hardware

## Main Components

| Component | Role |
|---|---|
| Raspberry Pi 4 | Central coordinator and vision processing |
| Pi Camera V2 | Image acquisition for ArUco detection |
| ESP32 DevKit V1 | AGV motor controller |
| Raspberry Pi Pico W | Robotic arm controller |
| DC encoder motors | AGV drive motors |
| TB6612FNG | DC motor driver |
| Nema 17 stepper motors | Robotic arm joints |
| TB6600 | Stepper motor drivers |
| MG90S servo | Gripper actuation |

## Notes

- The AGV uses a differential-drive model.
- The camera is mounted on the robot and detects ArUco markers.
- The arm uses inverse kinematics to move to target pickup/drop positions.
- Actual mechanical dimensions should be updated in the configuration files.
