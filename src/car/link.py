"""Send drive commands to the car over UDP, safely (SRS FR-4, NFR-3, NFR-4, NFR-5).

- A background thread re-sends the current command `send_hz` times per second ("heartbeat"):
  UDP packets can get lost, and the car expects to hear from us regularly.
- The car only moves while the link is **armed**. Disarmed (the default), it always sends "stop".
- Watchdog: if the control loop stops giving new commands for `command_timeout` seconds
  (program stuck, video frozen), the link sends "stop" until a new command arrives.
- Closing the link (also on errors / Ctrl+C, via `with CarLink(...)`) sends a burst of "stop" packets.
"""

from __future__ import annotations

import socket
import threading
import time

from src.car.protocol import command_packet, stop_packet
from src.config import CarConfig


class CarLink:
    def __init__(self, cfg: CarConfig, max_speed: float = 100.0):
        self.cfg = cfg
        self.max_speed = max_speed  # NFR-5: never send more than this Speed %
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._addr = (cfg.ip, cfg.control_port)
        self._lock = threading.Lock()
        self._wheel, self._speed = 50.0, 0.0
        self._reverse_ok = False
        self._last_set = 0.0
        self._armed = False
        self.packets_sent = 0
        self.watchdog_stops = 0
        self.last_error: str | None = None
        self._running = True
        self._thread = threading.Thread(target=self._loop, name="car-link", daemon=True)
        self._thread.start()

    # ------------------------------------------------------------ control
    def arm(self) -> None:
        """Allow the car to move (the Start button)."""
        with self._lock:
            self._armed = True
            self._last_set = time.perf_counter()

    def disarm(self) -> None:
        """Stop the car and keep it stopped (the Stop button)."""
        with self._lock:
            self._armed = False
            self._speed = 0.0
        self._burst_stop(3)

    @property
    def armed(self) -> bool:
        return self._armed

    def set(self, wheel: float, speed: float, allow_reverse: bool = False) -> None:
        """New command from the control loop (Wheel %, Speed %). Negative Speed = reverse, honoured only
        with allow_reverse (manual driving, or the lost-line recovery); otherwise it means stop."""
        with self._lock:
            self._wheel = float(wheel)
            low = -self.max_speed if allow_reverse else 0.0
            self._speed = float(min(max(speed, low), self.max_speed))
            self._reverse_ok = allow_reverse
            self._last_set = time.perf_counter()

    def current_packet(self) -> tuple[bytes, bool]:
        """(packet to send now, whether it is a stop because of the watchdog)."""
        with self._lock:
            stale = time.perf_counter() - self._last_set > self.cfg.command_timeout
            if not self._armed:
                return stop_packet(self.cfg), False
            if stale:
                return stop_packet(self.cfg), True
            return command_packet(self._wheel, self._speed, self.cfg, self._reverse_ok), False

    # ------------------------------------------------------------ sending
    def _send(self, packet: bytes) -> None:
        try:
            self._sock.sendto(packet, self._addr)
            self.packets_sent += 1
            self.last_error = None
        except OSError as e:  # e.g. not connected to the car's WiFi yet
            self.last_error = str(e)

    def _loop(self) -> None:
        period = 1.0 / self.cfg.send_hz
        next_t = time.perf_counter()
        was_stale = False
        while self._running:
            packet, stale = self.current_packet()
            if stale and not was_stale:
                self.watchdog_stops += 1
            was_stale = stale
            self._send(packet)
            next_t += period
            time.sleep(max(0.0, next_t - time.perf_counter()))

    def _burst_stop(self, n: int = 10) -> None:
        for _ in range(n):
            self._send(stop_packet(self.cfg))
            time.sleep(0.02)

    def close(self) -> None:
        """Stop the car (several packets, in case some are lost) and shut down."""
        with self._lock:
            self._armed = False
            self._speed = 0.0
        self._running = False
        self._thread.join(timeout=1)
        self._burst_stop(10)
        self._sock.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
