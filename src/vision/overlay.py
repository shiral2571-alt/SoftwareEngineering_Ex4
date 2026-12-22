"""Draw the middle line and the Wheel / Speed commands on a frame (SRS FR-15, FR-16)."""

from __future__ import annotations

import cv2
import numpy as np

from src.control.controller import Command
from src.vision.lane_detector import LaneResult

YELLOW = (0, 255, 255)
CYAN = (255, 255, 0)
WHITE = (255, 255, 255)
BLACK = (0, 0, 0)
RED = (0, 0, 255)
GREEN = (0, 200, 0)
MODE_COLORS = {"dashed": GREEN, "edges": (0, 200, 255), "hold": (0, 140, 255), "lost": RED}


def _text(img, text, org, size, color=WHITE, thick=2):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, size, BLACK, thick + 3, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, size, color, thick, cv2.LINE_AA)


def _draw_minimap(img, lane: LaneResult, s: float) -> None:
    """Small bird's-eye view (top right): floor, detected lines, middle line."""
    g = lane.debug["ground"]
    bev = lane.debug["bev"].copy()
    bev[lane.debug["mask"] > 0] = (255, 0, 255)
    bev[lane.debug["edge_mask"] > 0] = (0, 0, 200)
    if len(lane.path_ground) >= 2:
        pts = np.array([g.ground_to_bev(p) for p in lane.path_ground], np.int32).reshape(-1, 1, 2)
        cv2.polylines(bev, [pts], False, YELLOW, 2)
    cv2.drawContours(bev, lane.debug["chain"], -1, GREEN, 1)
    mh = int(220 * s)
    mw = int(mh * bev.shape[1] / bev.shape[0])
    mini = cv2.resize(bev, (mw, mh))
    x0, y0 = img.shape[1] - mw - int(60 * s), int(10 * s)
    img[y0:y0 + mh, x0:x0 + mw] = mini
    cv2.rectangle(img, (x0, y0), (x0 + mw, y0 + mh), WHITE, 1)


def draw_overlay(
    frame: np.ndarray,
    lane: LaneResult,
    cmd: Command,
    fps: float | None = None,
    extra: str | None = None,
    show_lines: bool = False,
) -> np.ndarray:
    """Return a copy of `frame` with the middle line (yellow), target, and Wheel/Speed HUD."""
    img = frame.copy()
    h, w = img.shape[:2]
    s = w / 960.0  # scale drawing to the frame size
    t = max(1, int(round(2 * s)))

    if show_lines and "bev" in lane.debug:  # bird's-eye mini-map with the detected line pixels
        _draw_minimap(img, lane, s)

    # middle line
    if len(lane.path) >= 2:
        pts = np.array(lane.path, np.int32).reshape(-1, 1, 2)
        cv2.polylines(img, [pts], False, BLACK, 5 * t + 4, cv2.LINE_AA)
        cv2.polylines(img, [pts], False, YELLOW, 5 * t, cv2.LINE_AA)

    # target point and steering ray
    ox, oy = int(lane.origin[0]), int(lane.origin[1])
    if cmd.target is not None:
        tx, ty = int(cmd.target[0]), int(cmd.target[1])
        cv2.line(img, (ox, oy), (tx, ty), CYAN, t, cv2.LINE_AA)
        cv2.circle(img, (tx, ty), 6 * t, CYAN, -1, cv2.LINE_AA)

    # HUD text, top-left
    fs = 0.9 * s
    _text(img, f"Wheel {cmd.wheel:5.1f}%", (int(15 * s), int(40 * s)), fs, YELLOW)
    _text(img, f"Speed {cmd.speed:5.1f}%", (int(15 * s), int(80 * s)), fs, YELLOW)
    status = f"{lane.mode.upper()}  {lane.surface}"
    if fps is not None:
        status += f"  {fps:4.0f} fps"
    _text(img, status, (int(15 * s), int(115 * s)), 0.6 * s, MODE_COLORS.get(lane.mode, WHITE), max(1, t - 1))
    if extra:
        _text(img, extra, (int(15 * s), int(145 * s)), 0.55 * s, WHITE, max(1, t - 1))
    if cmd.note:
        _text(img, cmd.note, (int(15 * s), int(180 * s)), 0.8 * s, RED, t)

    # wheel gauge: horizontal bar at the bottom, 0 % left .. 100 % right
    bw, bh = int(300 * s), int(16 * s)
    bx, by = (w - bw) // 2, h - int(30 * s)
    cv2.rectangle(img, (bx, by), (bx + bw, by + bh), BLACK, -1)
    cv2.rectangle(img, (bx, by), (bx + bw, by + bh), WHITE, max(1, t - 1))
    cv2.line(img, (bx + bw // 2, by - int(4 * s)), (bx + bw // 2, by + bh + int(4 * s)), WHITE, max(1, t - 1))
    mx = bx + int(bw * np.clip(cmd.wheel, 0, 100) / 100)
    cv2.rectangle(img, (mx - int(5 * s), by - int(5 * s)), (mx + int(5 * s), by + bh + int(5 * s)), YELLOW, -1)

    # speed gauge: vertical bar on the right
    sw, sh = int(16 * s), int(160 * s)
    sx, sy = w - int(40 * s), int(20 * s)
    cv2.rectangle(img, (sx, sy), (sx + sw, sy + sh), BLACK, -1)
    fill = int(sh * np.clip(cmd.speed, 0, 100) / 100)
    cv2.rectangle(img, (sx, sy + sh - fill), (sx + sw, sy + sh), GREEN, -1)
    cv2.rectangle(img, (sx, sy), (sx + sw, sy + sh), WHITE, max(1, t - 1))
    return img


def open_window(name: str, shape, width: int = 1280) -> None:
    """A resizable window at least `width` px wide (the car video now arrives at 640 px: a quarter screen)."""
    h, w = shape[:2]
    cv2.namedWindow(name, cv2.WINDOW_NORMAL)
    scale = max(1.0, width / w)
    cv2.resizeWindow(name, int(w * scale), int(h * scale))
