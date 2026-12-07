"""Draw simple synthetic FPV-like track frames for tests (no video files needed)."""

import cv2
import numpy as np


def track_frame(w=480, h=270, center_shift=0.0, board=True, dashes=True, edges=True):
    """A straight road seen in perspective: solid edges + dashed center line.

    center_shift: where the road's center line meets the bottom of the image, as a fraction of
    half the width (+ = right of the camera).
    """
    bg, ink = ((235, 235, 235), (20, 20, 20)) if board else ((60, 45, 40), (240, 240, 240))
    img = np.full((h, w, 3), bg, np.uint8)
    img[: int(0.5 * h)] = (150, 140, 130)  # "room" above the horizon
    y_far, y_near = int(0.58 * h), h - 1
    cx_near = w / 2 + center_shift * w / 2
    cx_far = w / 2 + center_shift * w / 8
    s = w / 480
    if edges:
        for side in (-1, 1):
            cv2.line(img, (int(cx_far + side * 40 * s), y_far), (int(cx_near + side * 230 * s), y_near), ink,
                     max(2, int(5 * s)))
    if dashes:
        n = 7
        for i in range(n):
            t0, t1 = i / n, (i + 0.55) / n
            p0 = (int(cx_near + (cx_far - cx_near) * t0), int(y_near + (y_far - y_near) * t0))
            p1 = (int(cx_near + (cx_far - cx_near) * t1), int(y_near + (y_far - y_near) * t1))
            cv2.line(img, p0, p1, ink, max(2, int((7 - 0.6 * i) * s)))
    return img


def blank_frame(w=480, h=270, board=True):
    img = np.full((h, w, 3), (235, 235, 235) if board else (60, 45, 40), np.uint8)
    img[: int(0.5 * h)] = (150, 140, 130)
    return img
