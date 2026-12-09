"""Find HSV thresholds for an object, offline, on a saved image (no ROS needed).

With a display:   python3 hsv_tuner.py image.png
    Sliders for H/S/V min and max, the mask updates live. Click on the object to
    print its HSV value. Press q to print the final range and quit.

Without a display (SSH, no X):   python3 hsv_tuner.py image.png --at 320 240
    Prints the HSV at that pixel and a suggested range (median of a 9x9 patch, +-10 in H).
"""

import argparse

import cv2
import numpy as np


def suggest(hsv: np.ndarray, x: int, y: int, r: int = 4):
    patch = hsv[max(y - r, 0): y + r + 1, max(x - r, 0): x + r + 1].reshape(-1, 3)
    h, s, v = np.median(patch, axis=0).astype(int)
    low = (max(h - 10, 0), max(s - 60, 40), max(v - 60, 40))
    high = (min(h + 10, 179), 255, 255)
    return (h, s, v), low, high


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("image")
    ap.add_argument("--at", nargs=2, type=int, metavar=("X", "Y"))
    a = ap.parse_args()
    img = cv2.imread(a.image)
    if img is None:
        raise SystemExit(f"cannot read {a.image}")
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)

    if a.at:
        px, low, high = suggest(hsv, *a.at)
        print(f"HSV at {tuple(a.at)}: {px}\nsuggested low={low} high={high}")
        if px[0] < 10 or px[0] > 170:
            print("red wraps around H=0: also use the range near the other end (170-179 or 0-10)")
        return

    win = "hsv_tuner (q to quit)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    for name, maxv, init in (("H min", 179, 0), ("H max", 179, 179), ("S min", 255, 80),
                             ("S max", 255, 255), ("V min", 255, 50), ("V max", 255, 255)):
        cv2.createTrackbar(name, win, init, maxv, lambda _: None)

    def on_click(event, x, y, *_):
        if event == cv2.EVENT_LBUTTONDOWN and x < img.shape[1]:
            px, low, high = suggest(hsv, x, y)
            print(f"HSV at ({x},{y}) = {px}  suggested low={low} high={high}")
    cv2.setMouseCallback(win, on_click)

    while True:
        g = {n: cv2.getTrackbarPos(n, win) for n in ("H min", "H max", "S min", "S max", "V min", "V max")}
        low, high = (g["H min"], g["S min"], g["V min"]), (g["H max"], g["S max"], g["V max"])
        mask = cv2.inRange(hsv, low, high)
        view = np.hstack([img, cv2.bitwise_and(img, img, mask=mask)])
        cv2.imshow(win, view)
        if cv2.waitKey(30) & 0xFF == ord("q"):
            break
    cv2.destroyAllWindows()
    print(f"low={low} high={high}")


if __name__ == "__main__":
    main()
