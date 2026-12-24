"""Synthetic FPV frames for tests (no video files needed).

A road is drawn on a top-down picture of the floor (in camera heights h, like the detector uses)
and then projected into a camera image with the same pinhole model as the detector.
"""

import cv2
import numpy as np

from src.config import VisionConfig

PPU = 20  # top-down canvas pixels per h
X_RANGE, Z_MIN, Z_MAX = 8.0, 0.5, 40.0


def _floor_canvas(board, shift, curve, dashes, edges, dash_len=None, period=None):
    cfg = VisionConfig()
    road_width = cfg.road_width_board if board else cfg.road_width_mat
    period = period or (cfg.dash_period_board if board else cfg.dash_period_mat)
    dash_len = dash_len or 0.55 * period
    bg, ink = ((235, 235, 235), (20, 20, 20)) if board else ((60, 45, 40), (240, 240, 240))
    w, h = int(2 * X_RANGE * PPU), int((Z_MAX - Z_MIN) * PPU)
    canvas = np.full((h, w, 3), bg, np.uint8)

    def to_px(x, z):
        return int(round((x + X_RANGE) * PPU)), int(round((Z_MAX - z) * PPU))

    def center_x(z):
        return shift + curve * z * z

    zs = np.arange(Z_MIN, Z_MAX, 0.05)
    if edges:
        for side in (-1, 1):
            pts = np.array([to_px(center_x(z) + side * road_width / 2, z) for z in zs], np.int32)
            cv2.polylines(canvas, [pts.reshape(-1, 1, 2)], False, ink, max(2, int(0.15 * PPU)))
    if dashes:
        z = Z_MIN
        while z < Z_MAX:
            seg = np.array([to_px(center_x(t), t) for t in np.arange(z, z + dash_len, 0.05)], np.int32)
            cv2.polylines(canvas, [seg.reshape(-1, 1, 2)], False, ink, max(2, int(0.15 * PPU)))
            z += period
    return canvas


def track_frame(w=480, h=270, center_shift=0.0, board=True, dashes=True, edges=True, curve=0.0,
                horizon=None, focal=None, dash_len=None, period=None):
    """FPV frame of a road. center_shift: lateral offset of the middle line in h (+ = right).
    curve: the middle line bends as x = shift + curve * z^2. horizon/focal: camera model
    (fractions of height/width), default = the detector's. dash_len/period: size of the dashes in h."""
    cfg = VisionConfig()
    cx = cfg.camera_x * w
    yh = (horizon if horizon is not None else cfg.horizon) * h
    f = (focal if focal is not None else cfg.focal) * w
    canvas = _floor_canvas(board, center_shift, curve, dashes, edges, dash_len, period)
    # image pixel -> floor (X, Z) -> canvas pixel
    img_to_ground = np.array([[1, 0, -cx], [0, 0, f], [0, 1, -yh]], float)
    ground_to_canvas = np.array([[PPU, 0, X_RANGE * PPU], [0, -PPU, Z_MAX * PPU], [0, 0, 1]], float)
    img_to_canvas = ground_to_canvas @ img_to_ground
    img = cv2.warpPerspective(canvas, img_to_canvas, (w, h), flags=cv2.WARP_INVERSE_MAP | cv2.INTER_AREA,
                              borderValue=(150, 140, 130))
    img[: int(yh) + 1] = (150, 140, 130)  # "room" above the horizon
    return img


def blank_frame(w=480, h=270, board=True):
    return track_frame(w, h, board=board, dashes=False, edges=False)
