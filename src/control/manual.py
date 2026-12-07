"""Keyboard driving, for trying the simulator by hand (not for races: SRS C-1, no human in the loop).

Keys (letters or arrow keys):
  A / Left    steer left        (the wheel returns to straight when you let go)
  D / Right   steer right
  W / Up      faster            (speed stays where you leave it, like cruise control)
  S / Down    slower
  Space       stop
"""

from __future__ import annotations

from src.control.controller import STRAIGHT, Command

# cv2.waitKeyEx codes for arrow keys (Windows, Linux GTK, macOS)
LEFT = {2424832, 65361, 63234}
RIGHT = {2555904, 65363, 63235}
UP = {2490368, 65362, 63232}
DOWN = {2621440, 65364, 63233}


class ManualDriver:
    def __init__(self, steer_step: float = 15.0, speed_step: float = 10.0, max_speed: float = 100.0,
                 release_after: float = 0.15, return_rate: float = 200.0):
        self.steer_step, self.speed_step, self.max_speed = steer_step, speed_step, max_speed
        self.release_after = release_after  # s without a steering key = key released
        self.return_rate = return_rate  # % per second back toward straight
        self.wheel, self.speed = STRAIGHT, 0.0
        self._since_steer = 1e9

    def handle_key(self, key: int) -> bool:
        """Process one key code from cv2.waitKeyEx. Returns True if it was a driving key."""
        if key < 0:
            return False
        ch = chr(key & 0xFF).lower() if key < 256 else ""
        if ch == "a" or key in LEFT:
            self.wheel = max(0.0, min(self.wheel, STRAIGHT) - self.steer_step)
            self._since_steer = 0.0
        elif ch == "d" or key in RIGHT:
            self.wheel = min(100.0, max(self.wheel, STRAIGHT) + self.steer_step)
            self._since_steer = 0.0
        elif ch == "w" or key in UP:
            self.speed = min(self.max_speed, self.speed + self.speed_step)
        elif ch == "s" or key in DOWN:
            self.speed = max(0.0, self.speed - self.speed_step)
        elif ch == " ":
            self.speed = 0.0
        else:
            return False
        return True

    def command(self, dt: float) -> Command:
        """The command for this frame; the wheel drifts back to straight once steering keys are released."""
        self._since_steer += dt
        if self._since_steer > self.release_after:
            step = self.return_rate * dt
            if self.wheel > STRAIGHT:
                self.wheel = max(STRAIGHT, self.wheel - step)
            else:
                self.wheel = min(STRAIGHT, self.wheel + step)
        return Command(wheel=round(self.wheel, 1), speed=round(self.speed, 1))
