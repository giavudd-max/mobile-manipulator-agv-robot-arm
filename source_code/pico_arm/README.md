# Pico W Robotic Arm Firmware

This folder contains the MicroPython firmware for the robotic arm controller.

The main file on the Pico W should be named:

```text
main.py
```

Do not hard-code WiFi credentials in `main.py` for a public repository. Use a local-only `secrets.py` file and commit only `secrets.example.py`.
