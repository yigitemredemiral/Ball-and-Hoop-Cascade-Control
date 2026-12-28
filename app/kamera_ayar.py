"""Live USB camera check: picture and real frame rate (repeated frames are not counted). Never talks to the board.

Keys: s = camera driver settings, q or Esc = close.   python kamera_ayar.py [camera index] [--test]
"""
import sys
import time
from collections import deque

import cv2
import numpy as np

args = [a for a in sys.argv[1:] if a.isdigit()]
test = "--test" in sys.argv
cap = cv2.VideoCapture(int(args[0]) if args else 0, cv2.CAP_DSHOW)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
cap.set(cv2.CAP_PROP_FPS, 60)
if not cap.isOpened():
    sys.exit("Kamera acilamadi")
WIN = "Kamera ayari"
cv2.namedWindow(WIN, cv2.WINDOW_AUTOSIZE)
cv2.setWindowProperty(WIN, cv2.WND_PROP_TOPMOST, 1)
stamps, prev, t0 = deque(maxlen=200), None, time.perf_counter()
while True:
    ok, img = cap.read()
    now = time.perf_counter()
    if ok:
        if prev is None or np.any(img[::4, ::4] != prev):
            stamps.append(now)
        prev = img[::4, ::4].copy()
        while stamps and now - stamps[0] > 2.0:
            stamps.popleft()
        fps = (len(stamps) - 1) / (stamps[-1] - stamps[0]) if len(stamps) > 2 else 0.0
        col = (0, 170, 0) if fps >= 27 else (0, 140, 255) if fps >= 18 else (0, 0, 230)
        bar = np.full((64, img.shape[1], 3), 255, np.uint8)
        cv2.putText(bar, f"{fps:4.1f} FPS", (12, 44), cv2.FONT_HERSHEY_SIMPLEX, 1.3, col, 3, cv2.LINE_AA)
        cv2.putText(bar, f"hedef 30    parlaklik {img.mean():.0f}    s: ayarlar   q: kapat", (225, 39),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (60, 60, 60), 1, cv2.LINE_AA)
        cv2.imshow(WIN, np.vstack((bar, img)))
    k = cv2.waitKey(1) & 0xFF
    if k in (27, ord("q")) or cv2.getWindowProperty(WIN, cv2.WND_PROP_VISIBLE) < 1:
        break
    if k == ord("s"):
        cap.set(cv2.CAP_PROP_SETTINGS, 1)
    if test and now - t0 > 5:
        print(f"fps {fps:.1f}")
        break
cap.release()
cv2.destroyAllWindows()
