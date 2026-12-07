"""Drive packets for the RC car (SRS FR-4): Wheel/Speed in percent -> 16-byte UDP packet."""

from __future__ import annotations

from src.config import CarConfig


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def percent_to_bytes(wheel: float, speed: float, cfg: CarConfig) -> tuple[int, int]:
    """Wheel 0..100 % (50 = straight) and Speed 0..100 % (forward only) -> (steering byte, throttle byte)."""
    wheel, speed = clamp(wheel, 0, 100), clamp(speed, 0, 100)
    if wheel <= 50:
        steer = cfg.steer_left + (cfg.steer_center - cfg.steer_left) * wheel / 50
    else:
        steer = cfg.steer_center + (cfg.steer_right - cfg.steer_center) * (wheel - 50) / 50
    if speed <= 0:
        throttle = cfg.throttle_stop
    else:  # the motor needs a minimum push to move at all
        throttle = cfg.throttle_min + (cfg.throttle_full - cfg.throttle_min) * speed / 100
    return int(round(clamp(steer, 0, 255))), int(round(clamp(throttle, 0, 255)))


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


def command_packet(wheel: float, speed: float, cfg: CarConfig) -> bytes:
    return build_packet(*percent_to_bytes(wheel, speed, cfg), cfg)
