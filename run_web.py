"""Phone web app: control the car (or the simulator) from a phone browser (stage 6).

    python run_web.py                    # simulator (no car needed)
    python run_web.py --car              # the real car (laptop connected to the car's WiFi)
    python run_web.py --car --back-up --max-speed 36   # a board with hairpins
    python run_web.py --video data/4.mp4 # a recorded video (rehearsal, commands go nowhere)

Then open the address it prints on the phone. The phone must be on the same network as the laptop:
with the car, the easiest is to connect the phone to the car's WiFi too.
The first time, Windows asks whether Python may use the network: allow it (private networks),
otherwise the phone cannot connect.
"""

from __future__ import annotations

import argparse
import logging
import socket

from src.car.profile import apply_profile, choose_car, describe
from src.config import load_config, use_car_camera
from src.webapp.server import create_app
from src.webapp.session import CarBackend, DriveSession, SimBackend, VideoBackend


def local_addresses(car_ip: str | None = None) -> list[str]:
    """IPv4 addresses of this laptop that a phone could use (the one toward the car first)."""
    found = []
    probes = [car_ip] if car_ip else []
    probes += ["8.8.8.8", "192.168.1.1", "10.0.0.1"]
    for target in probes:
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.connect((target, 80))  # no packet is sent; asks the OS which address it would use
            found.append(s.getsockname()[0])
            s.close()
        except OSError:
            pass
    try:
        found += socket.gethostbyname_ex(socket.gethostname())[2]
    except OSError:
        pass
    out = []
    for a in found:
        if a not in out and not a.startswith("127."):
            out.append(a)
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group()
    src.add_argument("--car", action="store_true", help="drive the real car")
    src.add_argument("--video", help="use a recorded video as the camera")
    ap.add_argument("--track", default="course", help="simulator track: oval | course | random:<seed>")
    ap.add_argument("--style", default="board", choices=["board", "mat"])
    ap.add_argument("--config", help="config TOML file (default: config.toml)")
    ap.add_argument("--port", type=int, help="web port (default: [web] port = 5000)")
    ap.add_argument("--no-record", action="store_true")
    ap.add_argument("--car-camera", action="store_true",
                    help="with --video: use the car's camera model ([car] camera_horizon/focal)")
    ap.add_argument("--car-name", help="with --car: car name (its WiFi name); default: the connected WiFi")
    ap.add_argument("--max-speed", type=float,
                    help="speed limit in %% when the page opens (default: 30 with --car, else [control] max_speed)")
    ap.add_argument("--back-up", action="store_true",
                    help="short back-ups in bends the car cannot make in one go (for a board with hairpins)")
    args = ap.parse_args()
    cfg = load_config(args.config)
    if args.car:
        name = choose_car(args.car_name)
        print(describe(name, apply_profile(cfg, name)))  # this car's calibration: cars/<wifi>.toml
    elif args.car_camera:
        use_car_camera(cfg)
    cfg.control.plan_back = cfg.control.plan_back or args.back_up
    limit = args.max_speed if args.max_speed is not None else 30.0 if args.car else cfg.control.max_speed
    port = args.port or cfg.web.port

    try:
        if args.car:
            backend = CarBackend(cfg)
        elif args.video:
            backend = VideoBackend(cfg, args.video)
        else:
            backend = SimBackend(cfg, track=args.track, style=args.style)
    except ConnectionError as e:
        print(f"{e}\nRun `python check_car.py` to find the problem.")
        return

    session = DriveSession(cfg, backend, record=not args.no_record,
                           jpeg_width=cfg.web.jpeg_width, jpeg_quality=cfg.web.jpeg_quality)
    session.set_speed_limit(limit)
    app = create_app(session)
    logging.getLogger("werkzeug").setLevel(logging.WARNING)  # no line per request

    print(f"\n  The Amazing Race - web app ({backend.name})")
    addrs = local_addresses(cfg.car.ip if args.car else None)
    if addrs:
        print("  Open on the phone (same WiFi as this laptop):")
        print(f"      http://{addrs[0]}:{port}")
        if len(addrs) > 1:
            print("  Other adapters of this laptop (virtual ones such as WSL / VirtualBox won't work):")
            for a in addrs[1:]:
                print(f"      http://{a}:{port}")
    print(f"  On this laptop: http://localhost:{port}")
    print("  Phone can't open it? Campus/office WiFi often blocks devices from reaching each other:")
    print("  connect the laptop to the phone's hotspot and run this again (see README).")
    print("  Ctrl+C to quit (the car stops).\n")
    try:
        app.run(host="0.0.0.0", port=port, threaded=True, use_reloader=False)
    finally:
        session.close()


if __name__ == "__main__":
    main()
