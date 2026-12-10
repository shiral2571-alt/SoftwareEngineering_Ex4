"""Keyboard driving, for testing and moving the car around (never in a race: SRS C-1).

Hold to drive, like a toy remote control:
  W / Up      forward while held (at the current speed limit)
  S / Down    backward while held (reverse is allowed only in manual driving)
  A / Left    steer left while held  (the wheel returns to straight when released)
  D / Right   steer right while held
  + / -       speed limit up / down (handled by the caller, which owns the limit)

Holding a key: OpenCV only reports key *presses* (plus the keyboard's auto-repeat), not releases.
On Windows we read the real key state from the system (GetAsyncKeyState), and only while our own
window is in front, so typing in another program never drives the car. Elsewhere a key counts as
held for a short time after its last press/repeat.
"""

from __future__ import annotations

import sys
import time

from src.control.controller import STRAIGHT, Command

# cv2.waitKeyEx codes for arrow keys (Windows, Linux GTK, macOS)
LEFT = {2424832, 65361, 63234}
RIGHT = {2555904, 65363, 63235}
UP = {2490368, 65362, 63232}
DOWN = {2621440, 65364, 63233}

# Windows virtual-key codes
_VK = {"w": (0x57, 0x26), "s": (0x53, 0x28), "a": (0x41, 0x25), "d": (0x44, 0x27)}  # letter, arrow


def key_name(key: int) -> str:
    """Name of a cv2.waitKeyEx code: 'w' 'a' 's' 'd' for letters and arrows, else the character."""
    if key in UP:
        return "w"
    if key in DOWN:
        return "s"
    if key in LEFT:
        return "a"
    if key in RIGHT:
        return "d"
    if 0 <= key < 256:
        return chr(key & 0xFF).lower()
    return ""


class KeyReader:
    """Which driving keys are held down right now."""

    def __init__(self, window_title: str | None = None, hold_timeout: float = 0.55, use_os: bool = True):
        self.window_title = window_title
        self.hold_timeout = hold_timeout  # fallback: first auto-repeat comes ~0.5 s after the press
        self._last: dict[str, float] = {}
        self._user32 = None
        if use_os and sys.platform == "win32":
            try:
                import ctypes
                self._user32 = ctypes.windll.user32
            except (ImportError, AttributeError, OSError):
                self._user32 = None

    def feed(self, key: int) -> None:
        """Tell the reader about a key event from cv2.waitKeyEx (needed for the fallback)."""
        name = key_name(key)
        if name in _VK:
            self._last[name] = time.perf_counter()

    def _our_window_in_front(self) -> bool:
        if not self.window_title:
            return True
        import ctypes
        hwnd = self._user32.GetForegroundWindow()
        buf = ctypes.create_unicode_buffer(256)
        self._user32.GetWindowTextW(hwnd, buf, 256)
        return buf.value == self.window_title

    def down(self, name: str) -> bool:
        if self._user32 is not None:
            if not self._our_window_in_front():
                return False
            return any(self._user32.GetAsyncKeyState(vk) & 0x8000 for vk in _VK[name])
        t = self._last.get(name)
        return t is not None and time.perf_counter() - t < self.hold_timeout


class ManualDriver:
    def __init__(self, steer_rate: float = 250.0, return_rate: float = 300.0, max_steer: float = 50.0,
                 reverse_speed: float = 40.0):
        self.steer_rate = steer_rate  # % per second while A/D is held
        self.return_rate = return_rate  # % per second back to straight when released
        self.max_steer = max_steer  # % from straight (50 = full lock)
        self.reverse_speed = reverse_speed  # % used for S (capped by the speed limit)
        self.wheel = STRAIGHT

    def command(self, dt: float, keys: KeyReader, speed_limit: float) -> Command:
        left, right = keys.down("a"), keys.down("d")
        if left and not right:
            self.wheel = max(STRAIGHT - self.max_steer, self.wheel - self.steer_rate * dt)
        elif right and not left:
            self.wheel = min(STRAIGHT + self.max_steer, self.wheel + self.steer_rate * dt)
        else:  # released: back to straight
            step = self.return_rate * dt
            self.wheel = max(STRAIGHT, self.wheel - step) if self.wheel > STRAIGHT else min(STRAIGHT, self.wheel + step)
        fwd, back = keys.down("w"), keys.down("s")
        if fwd and not back:
            speed = speed_limit
        elif back and not fwd:
            speed = -min(self.reverse_speed, speed_limit)
        else:
            speed = 0.0
        note = "MANUAL" + (" - REVERSE" if speed < 0 else "")
        return Command(wheel=round(self.wheel, 1), speed=round(speed, 1), note=note)
