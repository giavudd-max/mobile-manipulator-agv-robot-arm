"""
Example configuration file for Raspberry Pi 4, camera, and robot parameters.

Usage:
1. Copy this file to config.py.
2. Update values according to your real hardware setup.
3. Do not commit config.py if it contains machine-specific or private settings.
"""

# =========================
# ArUco
# =========================
MARKER_LENGTH = 0.019  # meter
ARUCO_DICT = "DICT_6X6_100"
TARGET_IDS_PRIORITY = [0, 1, 2]

# =========================
# Camera
# =========================
FRAME_WIDTH = 1280
FRAME_HEIGHT = 960
FRAME_RATE = 60

# Valid values: "NONE", "CW_90", "CCW_90", "ROTATE_180"
FRAME_ROTATION = "CCW_90"

CAMERA_MATRIX_FILE = "camera_matrix.npy"
DIST_COEFFS_FILE = "dist_coeffs.npy"

# =========================
# Network
# =========================
PI_HOST = "0.0.0.0"

# Pico W robotic arm connects to this port
PI_ARM_PORT = 5000

# ESP32 AGV, if using a dedicated TCP port
PI_AGV_PORT = 5002

# Laptop GUI connects to this WebSocket port
PI_WS_PORT = 8765

# Backward compatibility
PI_PORT = PI_ARM_PORT

TCP_RESPONSE_TIMEOUT_SEC = 35.0

# =========================
# Command sending / display
# =========================
AUTO_SEND = True
SEND_PERIOD_SEC = 8.0
MIN_SEND_DELTA_MM = 7.0
MIN_SEND_DELTA_DEG = 8.0

SMOOTH_ALPHA = 0.8
SHOW_AXES = True
WINDOW_NAME = "pi4_aruco_to_robot_tcp_mm_rvec_tvec"

# =========================
# Camera position in robot frame
# Unit: mm
# =========================
CAMERA_ROBOT_X_MM = 0.0
CAMERA_ROBOT_Y_MM = 0.0
CAMERA_ROBOT_Z_MM = 0.0

# =========================
# Marker-to-grasp offset
# Unit: mm
# =========================
MARKER_TO_GRASP_X_MM = 0.0
MARKER_TO_GRASP_Y_MM = 0.0
MARKER_TO_GRASP_Z_MM = 0.0

# =========================
# Robot arm workspace limits
# Unit: mm
# =========================
CHECK_WORKSPACE_LIMITS = True

ROBOT_X_LIMIT_MM = (-330.0, 330.0)
ROBOT_Y_LIMIT_MM = (-330.0, 330.0)
ROBOT_Z_LIMIT_MM = (50.0, 300.0)

USE_FIXED_OBJECT_Z = True
OBJECT_Z_MM = 50.0

# Valid pickup distance range
PICK_DISTANCE_MIN_MM = 80.0
PICK_DISTANCE_MAX_MM = 330.0
PICK_DISTANCE_TARGET_MM = 220.0

# Drop positions by marker ID
DROP_POSITIONS_BY_ID = {
    0: [200.0, 0.0, 80.0],
    1: [200.0, 50.0, 80.0],
    2: [200.0, -50.0, 80.0],
}
