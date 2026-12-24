"""Drive packets for the RC car (SRS FR-4): Wheel/Speed in percent -> 16-byte UDP packet."""

from __future__ import annotations

from src.config import CarConfig


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def percent_to_bytes(wheel: float, speed: float, cfg: CarConfig, allow_reverse: bool = False) -> tuple[int, int]:
    """Wheel 0..100 % (50 = straight) and Speed 0..100 % -> (steering byte, throttle byte).
    Negative Speed (reverse, -100..0) only with allow_reverse (manual driving); otherwise it means stop."""
    wheel = clamp(wheel, 0, 100)
    speed = clamp(speed, -100 if allow_reverse else 0, 100)
    if wheel <= 50:
        steer = cfg.steer_left + (cfg.steer_center - cfg.steer_left) * wheel / 50
    else:
        steer = cfg.steer_center + (cfg.steer_right - cfg.steer_center) * (wheel - 50) / 50
    if speed < 0:  # reverse (manual only)
        throttle = cfg.throttle_reverse_min + (cfg.throttle_reverse_full - cfg.throttle_reverse_min) * -speed / 100
    elif speed == 0:
        throttle = cfg.throttle_stop
    else:  # the motor needs a minimum push to move at all
        throttle = cfg.throttle_min + (cfg.throttle_full - cfg.throttle_min) * speed / 100
    return int(round(clamp(steer, 0, 255))), int(round(clamp(throttle, 0, 255)))


def set_steer_range(cfg: CarConfig, reach: int) -> None:
    """Full lock = steer_center -/+ reach (64 = the course's 0x40..0xC0, 127 = the most a byte can say)."""
    reach = int(clamp(reach, 1, 127))
    side = -1 if cfg.steer_left < cfg.steer_right else 1  # keep a swapped car swapped
    cfg.steer_left, cfg.steer_right = cfg.steer_center + side * reach, cfg.steer_center - side * reach


def build_packet(steering: int, throttle: int, cfg: CarConfig) -> bytes:
    """The car's 16-byte packet with steering/throttle stamped in and a fresh XOR checksum."""
    packet = bytearray.fromhex(cfg.base_packet)
    packet[cfg.steering_byte] = int(clamp(steering, 0, 255))
    packet[cfg.throttle_byte] = int(clamp(throttle, 0, 255))
    checksum = 0
    for i in cfg.checksum_inputs:
        checksum ^= packet[i]
    packet[cfg.checksum_byte] = checksum
    return bytes(packet)


def stop_packet(cfg: CarConfig) -> bytes:
    return build_packet(cfg.steer_center, cfg.throttle_stop, cfg)


def command_packet(wheel: float, speed: float, cfg: CarConfig, allow_reverse: bool = False) -> bytes:
    return build_packet(*percent_to_bytes(wheel, speed, cfg, allow_reverse), cfg)
