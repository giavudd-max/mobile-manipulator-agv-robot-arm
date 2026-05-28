import cv2

# Tao anh Charuco board de in va dung hieu chinh camera.
# Don vi met, phai trung voi file calibrate_charuco.py.
SQUARES_X = 5
SQUARES_Y = 7
SQUARE_LENGTH = 0.03      # 3 cm
MARKER_LENGTH = 0.022     # 2.2 cm
ARUCO_DICT = cv2.aruco.DICT_6X6_100
OUTPUT_FILE = "charuco_board.png"

aruco_dict = cv2.aruco.getPredefinedDictionary(ARUCO_DICT)
board = cv2.aruco.CharucoBoard(
    (SQUARES_X, SQUARES_Y),
    SQUARE_LENGTH,
    MARKER_LENGTH,
    aruco_dict,
)

img = board.generateImage((2000, 2800), marginSize=40)
cv2.imwrite(OUTPUT_FILE, img)

print("Da tao file:", OUTPUT_FILE)
print("Khi in: chon 100% scale, tat Fit to page, dan len bia cung/phang.")
