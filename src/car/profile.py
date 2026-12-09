"""Per-car calibration files, chosen automatically by the car's WiFi name.

Every car is a little different (camera angle, motor, steering per side), so each one gets its own
file in `cars/`, named after its WiFi network (unique per car), e.g. `cars/WL_FPV_CAR_64899719.toml`:

    [car]
    camera_horizon = 0.595
    camera_focal = 0.46
    throttle_min = 0x8E
    steer_strength_left = 0.5

Only the values in the file change; everything else comes from config.toml. The calibration tools
write here (`calibrate_camera.py --write`, `check_car.py --throttle-test --write`), the driving
scripts read from here (`run_car.py`, `check_car.py`, `run_web.py --car`). Files are committed to git,
so both teammates share every car calibrated once.

Which car? 1) `--car NAME` if given; 2) the WiFi name saved next to the pictures (`car.txt`, written
by check_car.py), so calibration still works after reconnecting to the internet; 3) the WiFi network
the laptop is connected to now.
"""

from __future__ import annotations

import re
import subprocess
import sys
import tomllib
from pathlib import Path

from src.config import Config, _apply, use_car_camera

CARS_DIR = Path(__file__).resolve().parent.parent.parent / "cars"
CAR_FILE = "car.txt"  # WiFi name saved in a check_car run folder


def current_ssid() -> str | None:
    """Name of the WiFi network this computer is connected to (None if unknown)."""
    try:
        if sys.platform == "win32":
            out = subprocess.run(["netsh", "wlan", "show", "interfaces"], capture_output=True, text=True,
                                 timeout=5, errors="ignore").stdout
            return parse_netsh_ssid(out)
        if sys.platform == "darwin":
            out = subprocess.run(["networksetup", "-getairportnetwork", "en0"], capture_output=True,
                                 text=True, timeout=5).stdout
            m = re.search(r"Network:\s*(.+)", out)
            return m.group(1).strip() if m else None
        out = subprocess.run(["iwgetid", "-r"], capture_output=True, text=True, timeout=5).stdout.strip()
        return out or None
    except (OSError, subprocess.SubprocessError):
        return None


def on_car_network(car_ip: str) -> bool:
    """True if this computer has an address in the car's network (e.g. 172.16.11.x for 172.16.11.1),
    so a WiFi like the university's is never taken for a car."""
    import socket
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect((car_ip, 9))  # no packet is sent; asks the OS for the route
        local = s.getsockname()[0]
        s.close()
    except OSError:
        return False
    return local.rsplit(".", 1)[0] == car_ip.rsplit(".", 1)[0]


def parse_netsh_ssid(text: str) -> str | None:
    for line in text.splitlines():
        m = re.match(r"^\s*SSID\s*:\s*(.+?)\s*$", line)  # not "BSSID"
        if m:
            return m.group(1)
    return None


def profile_name(ssid: str) -> str:
    """File-safe name for a WiFi network."""
    return re.sub(r"[^A-Za-z0-9_.-]", "_", ssid.strip()) or "car"


def profile_path(name: str, cars_dir: Path = CARS_DIR) -> Path:
    return cars_dir / f"{profile_name(name)}.toml"


def choose_car(explicit: str | None = None, hint_dir: str | Path | None = None,
               car_ip: str = "172.16.11.1") -> str | None:
    """Which car: --car NAME, else car.txt in hint_dir (pictures folder), else the current WiFi
    if it is a car's network (the car's address is on it)."""
    if explicit:
        return explicit
    if hint_dir is not None:
        f = Path(hint_dir) / CAR_FILE
        if f.exists():
            name = f.read_text(encoding="utf-8").strip()
            if name:
                return name
    return current_ssid() if on_car_network(car_ip) else None


def apply_profile(cfg: Config, name: str | None, cars_dir: Path = CARS_DIR) -> Path | None:
    """Load the car's file (if it exists) into cfg.car, then switch to its camera and steering.
    Returns the file used, or None if this car is not calibrated yet."""
    path = profile_path(name, cars_dir) if name else None
    if path is not None and path.exists():
        with open(path, "rb") as fh:
            data = tomllib.load(fh)
        _apply(cfg.car, data.get("car", {}))
    else:
        path = None
    use_car_camera(cfg)
    return path


def write_values(name: str, values: dict[str, str], cars_dir: Path = CARS_DIR) -> Path:
    """Set `key = value` lines in the car's file (created if missing). Values are TOML literals."""
    path = profile_path(name, cars_dir)
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.exists():
        text = path.read_text(encoding="utf-8")
    else:
        text = (f"# Calibration of the car with WiFi \"{name}\" (see src/car/profile.py).\n"
                f"# Written by calibrate_camera.py / check_car.py --throttle-test; steer_strength_* by hand.\n"
                f"[car]\n")
    for key, value in values.items():
        if re.search(rf"^{key}\s*=", text, flags=re.M):
            text = re.sub(rf"^{key}\s*=.*$", f"{key} = {value}", text, flags=re.M)
        else:
            text = text.rstrip("\n") + f"\n{key} = {value}\n"
    path.write_text(text, encoding="utf-8")
    return path


def describe(name: str | None, path: Path | None) -> str:
    if not name:
        return "Car: unknown (not connected to a car's WiFi; use --car NAME). Using config.toml [car]."
    if path is None:
        return (f"Car: {name} - NOT CALIBRATED yet (no {profile_path(name).relative_to(CARS_DIR.parent)}). "
                f"Run the calibration steps in the README.")
    return f"Car: {name} - calibration {path.relative_to(CARS_DIR.parent)}"
