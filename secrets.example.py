"""
Example secret configuration file.

Usage:
1. Copy this file to secrets.py.
2. Update the WiFi and Raspberry Pi IP values.
3. Do not commit secrets.py to GitHub.

This file is safe to publish because it only contains placeholder values.
"""

WIFI_SSID = "your_wifi_name"
WIFI_PASS = "your_wifi_password"

# Raspberry Pi 4 IP address in the same WiFi network
PI_IP = "192.168.1.xxx"

# TCP port used by the Pico W robotic arm client
PI_PORT = 5000
