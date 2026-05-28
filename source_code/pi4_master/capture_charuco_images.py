import os
import cv2

from camera_pi import CameraPi
from config import FRAME_WIDTH, FRAME_HEIGHT, FRAME_RATE, FRAME_ROTATION

# File nay chay tren Raspberry Pi 4.
# Nhan S de chup anh calibration, ESC de thoat.
SAVE_DIR = "charuco_images"
os.makedirs(SAVE_DIR, exist_ok=True)

camera = CameraPi(
    kich_thuoc=(FRAME_WIDTH, FRAME_HEIGHT),
    frame_rate=FRAME_RATE,
    rotation=FRAME_ROTATION,
)

count = len([name for name in os.listdir(SAVE_DIR) if name.lower().endswith(".jpg")])

camera.bat_dau()
print("Nhan S de luu anh Charuco, ESC de thoat")
print("Thu muc luu:", SAVE_DIR)
print("Anh hien tai dang duoc sua xoay theo FRAME_ROTATION =", FRAME_ROTATION)

try:
    while True:
        frame_rgb = camera.doc_khung_hinh()
        frame_bgr = cv2.cvtColor(frame_rgb, cv2.COLOR_RGB2BGR)
        show = frame_bgr.copy()

        cv2.putText(show, "Saved: {}".format(count), (20, 35),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 255), 2)
        cv2.putText(show, "Nhan S de luu, ESC de thoat", (20, 75),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)

        cv2.imshow("capture_charuco_pi4", show)
        key = cv2.waitKey(1) & 0xFF

        if key == ord("s"):
            filename = os.path.join(SAVE_DIR, "{:02d}.jpg".format(count))
            cv2.imwrite(filename, frame_bgr)
            print("Da luu", filename)
            count += 1
        elif key == 27:
            break
finally:
    camera.dung()
    cv2.destroyAllWindows()
