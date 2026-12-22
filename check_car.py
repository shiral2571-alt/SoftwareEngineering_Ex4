"""Check the connection to the real car, step by step. Run this first when you get the car.

1. Turn on the car and connect the laptop to the car's WiFi network (e.g. "FPV-XXXX").
2. python check_car.py

Default check (the car does NOT move): network, video (resolution, frame rate, gaps), a snapshot,
whether the lane detector finds the line in the camera image, and sending "stop" commands.

Extra tests:
    python check_car.py --view            live camera + detection overlay (the car does NOT move)
    python check_car.py --steer-test      lift the car! wheels turn left, straight, right (no throttle)
    python check_car.py --drive-test 30   short push forward at Speed 30 % for 0.5 s (asks first)
    python check_car.py --throttle-test   find the smallest throttle that moves THIS car (+ --write)
    python check_car.py --steer-deadzone  lift the car: from which steering % the wheels turn (+ --write)
    python check_car.py --latency         point the camera at the laptop screen: measures video delay
    python check_car.py --latency-compare --write   the same for every way of reading the stream; saves the best
    python check_car.py --video data/4.mp4   try the whole check without a car (video from a file)

Settings (IP, ports, byte ranges) are in config.toml under [car]; see src/config.py (CarConfig).
"""

from __future__ import annotations

import argparse
import socket
import statistics
import sys
import time
from collections import Counter
from pathlib import Path

import cv2
import numpy as np

from src.car.link import CarLink
from src.car.protocol import percent_to_bytes
from src.car.video import LatestFrameSource
from src.car.profile import CAR_FILE, apply_profile, choose_car, describe
from src.config import load_config, video_source_args
from src.core.pipeline import Pipeline
from src.vision.overlay import open_window
from src.core.recorder import new_run_dir

OK, WARN, FAIL = "[ OK ]", "[WARN]", "[FAIL]"


class Tee:
    """Print to the screen and to a log file at the same time (the log survives Ctrl+C)."""

    def __init__(self, path: Path):
        self.screen = sys.stdout
        self.file = open(path, "a", encoding="utf-8")

    def write(self, text: str) -> int:
        self.screen.write(text)
        self.file.write(text)
        self.file.flush()
        return len(text)

    def flush(self) -> None:
        self.screen.flush()
        self.file.flush()


def say(status: str, msg: str) -> None:
    print(f"{status} {msg}")


def check_network(cfg) -> bool:
    print("\n--- 1. Network ---")
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect((cfg.ip, cfg.control_port))  # no packet is sent; just asks the OS for the route
        local = s.getsockname()[0]
        s.close()
    except OSError as e:
        say(FAIL, f"No route to the car at {cfg.ip}: {e}")
        print("       Is the laptop connected to the car's WiFi network?")
        return False
    same_net = local.rsplit(".", 1)[0] == cfg.ip.rsplit(".", 1)[0]
    if same_net:
        say(OK, f"Laptop {local} is on the car's network ({cfg.ip}).")
    else:
        say(WARN, f"Laptop address {local} is not on the car's network ({cfg.ip}).")
        print("       Connect to the car's WiFi, or set [car] ip in config.toml if your car uses another address.")
    return same_net


def check_video(url: str, src_args: dict, seconds: float, out_dir: Path, full_cfg):
    print("\n--- 2. Video ---")
    t0 = time.perf_counter()
    try:
        src = LatestFrameSource(url, open_timeout=5, **src_args)
    except ConnectionError:
        say(FAIL, f"Cannot open the video stream {url}")
        print("       Try the same URL in VLC (Media > Open Network Stream). If VLC fails too,")
        print("       the problem is the network/URL, not Python. Also try [car] rtsp_transport = \"tcp\".")
        return None
    say(OK, f"Stream opened in {time.perf_counter() - t0:.1f} s: {src.size[0]}x{src.size[1]} ({src.backend})")
    pipe = Pipeline(full_cfg)
    modes, gaps, last_t, snap = Counter(), [], None, None
    t_end = time.perf_counter() + seconds
    while time.perf_counter() < t_end:
        f = src.read(timeout=1.0 if snap else 8.0)  # ffmpeg needs a few seconds for the first frame
        if f is None:
            break
        if last_t is not None:
            gaps.append(f.time - last_t)
        last_t = f.time
        res = pipe.step(f.image, 1 / 25)
        modes[res.lane.mode] += 1
        snap = (f.image, res.overlay)
    if snap is None:
        say(FAIL, "No frames received.")
        src.close()
        return None
    cv2.imwrite(str(out_dir / "snapshot.jpg"), snap[0])
    cv2.imwrite(str(out_dir / "snapshot_overlay.jpg"), snap[1])
    fps = src.fps
    say(OK if fps >= 15 else WARN, f"Receiving {fps:.1f} frames/s (camera reports {src.reported_fps:.0f}).")
    if gaps:
        worst = max(gaps)
        say(OK if worst < 0.3 else WARN, f"Largest gap between frames: {worst * 1000:.0f} ms"
            + ("" if worst < 0.3 else "  (WiFi hiccups: stay close to the car, avoid crowded channels)"))
    n = max(1, sum(modes.values()))
    found = 100 * (n - modes["lost"]) / n
    say(OK if found > 50 else WARN, f"Lane detector found a line in {found:.0f} % of {n} frames "
        f"(put the car on the track for this to be meaningful).")
    print(f"       Snapshot saved: {out_dir / 'snapshot.jpg'} and snapshot_overlay.jpg")
    print("       Compare with data/4.mp4: the horizon should be near the middle of the image.")
    return src


def check_commands(cfg) -> None:
    print("\n--- 3. Commands (stop only, the car does not move) ---")
    with CarLink(cfg) as link:
        time.sleep(1.0)
        sent, err = link.packets_sent, link.last_error
    if err:
        say(FAIL, f"Sending failed: {err}")
    else:
        say(OK, f"Sent {sent} stop packets to {cfg.ip}:{cfg.control_port} in 1 s "
            f"(UDP gives no reply, so this only shows the laptop can send).")


def steer_test(cfg) -> None:
    print("\n--- Steering test: LIFT THE CAR so the wheels are in the air ---")
    input("       Press Enter when ready...")
    with CarLink(cfg) as link:
        link.arm()
        for wheel, label, secs in [(0, "LEFT", 1.5), (50, "STRAIGHT", 1.0), (100, "RIGHT", 1.5), (50, "STRAIGHT", 1.0)]:
            b = percent_to_bytes(wheel, 0, cfg)[0]
            print(f"       Wheel {wheel:3d} %  (byte 0x{b:02X})  -> the front wheels should point {label}")
            t_end = time.perf_counter() + secs
            while time.perf_counter() < t_end:
                link.set(wheel, 0)
                time.sleep(0.04)
    ans = input("       Did they turn LEFT first, then RIGHT? [y/n] ").strip().lower()
    if ans.startswith("y"):
        say(OK, "Steering direction is correct.")
    else:
        say(WARN, "Swap steer_left and steer_right under [car] in config.toml, then run the test again.")


def drive_test(cfg, speed: float) -> None:
    print(f"\n--- Drive test: Speed {speed:.0f} % for 0.5 s ---")
    print("       Put the car on the floor with at least 1 m of free space in front.")
    if input("       Type 'yes' to drive: ").strip().lower() != "yes":
        print("       Skipped.")
        return
    with CarLink(cfg) as link:
        link.arm()
        t_end = time.perf_counter() + 0.5
        while time.perf_counter() < t_end:
            link.set(50, speed)
            time.sleep(0.04)
        link.disarm()
    b = percent_to_bytes(50, speed, cfg)[1]
    print(f"       Sent throttle byte 0x{b:02X}.")
    print("       Did not move?  Raise [car] throttle_min.  Went backward?  Tell the team: the throttle")
    print("       direction is reversed on this car (throttle_min/throttle_full must be below throttle_stop).")


def throttle_test(cfg, car_name: str | None, write: bool, cars_dir: Path | None = None) -> None:
    """Raise the throttle step by step; the user presses Enter when the car starts to move."""
    import copy
    import threading

    print("\n--- Throttle test: find the smallest throttle that moves this car ---")
    print("       Put the car ON THE TRACK (same floor as for driving) with 1-2 m free in front.")
    print("       The throttle goes up a little every second. Press Enter AS SOON AS the car moves.")
    if input("       Type 'yes' to start: ").strip().lower() != "yes":
        print("       Skipped.")
        return
    moved = threading.Event()
    threading.Thread(target=lambda: (input(), moved.set()), daemon=True).start()
    found = None
    top = min(0xC0, cfg.throttle_stop + 0x40)
    with CarLink(cfg) as link:
        link.arm()
        for byte in range(cfg.throttle_stop + 2, top + 1, 2):
            one = copy.copy(cfg)
            one.throttle_min = one.throttle_full = byte  # Speed 100 % = exactly this byte
            link.cfg = one
            print(f"       throttle 0x{byte:02X} ...", flush=True)
            t_end = time.perf_counter() + 1.0
            while time.perf_counter() < t_end and not moved.is_set():
                link.set(50, 100)
                time.sleep(0.04)
            if moved.is_set():
                found = byte
                break
        link.disarm()
        link.cfg = cfg
    if found is None:
        say(WARN, f"The car did not move up to 0x{top:02X} (or Enter was not pressed). Charge the battery and retry.")
        return
    full = max(cfg.throttle_full, min(0xFF, found + 0x20))
    say(OK, f"The car starts moving at throttle 0x{found:02X}.")
    print("       Values for this car:")
    print(f"throttle_min = 0x{found:02X}\nthrottle_full = 0x{full:02X}")
    if write and car_name:
        from src.car.profile import CARS_DIR, write_values
        path = write_values(car_name, {"throttle_min": f"0x{found:02X}", "throttle_full": f"0x{full:02X}"},
                            cars_dir or CARS_DIR)
        print(f"       Written to {path} (this car's calibration).")
    elif write:
        say(WARN, "Unknown car (not on its WiFi?): not written. Use --car NAME.")


def _ramp_until_enter(link, label: str, wheels: list[float], step_s: float) -> float | None:
    """Send each wheel % (speed 0) for step_s seconds; return the one at which Enter was pressed."""
    import threading

    pressed = threading.Event()
    threading.Thread(target=lambda: (input(), pressed.set()), daemon=True).start()
    for wheel in wheels:
        print(f"       {label}: Wheel {wheel:.0f} % ({abs(wheel - 50):.0f} % from straight) ...", flush=True)
        t_end = time.perf_counter() + step_s
        while time.perf_counter() < t_end and not pressed.is_set():
            link.set(wheel, 0)
            time.sleep(0.04)
        if pressed.is_set():
            return wheel
    return None


def steer_deadzone_test(cfg, car_name: str | None, write: bool, cars_dir: Path | None = None,
                        step_s: float = 1.0) -> None:
    """Steering dead zone: turn the wheel command up slowly until the front wheels visibly move."""
    print("\n--- Steering dead zone test: LIFT THE CAR so the wheels are in the air ---")
    print("       The steering command grows a little every second, first to the right, then to the left.")
    print("       Watch the FRONT WHEELS and press Enter AS SOON AS they start to turn.")
    if input("       Type 'yes' to start: ").strip().lower() != "yes":
        print("       Skipped.")
        return
    found = {}
    with CarLink(cfg) as link:
        link.arm()
        for side, sign in (("right", 1), ("left", -1)):
            steps = [50 + sign * k for k in range(4, 51, 4)]
            w = _ramp_until_enter(link, side, steps, step_s)
            found[side] = None if w is None else abs(w - 50)
            t_end = time.perf_counter() + 0.6  # back to straight before the other side
            while time.perf_counter() < t_end:
                link.set(50, 0)
                time.sleep(0.04)
            if w is not None and side == "right":
                input("       Now the LEFT side. Press Enter to start...")
        link.disarm()
    if found.get("right") is None or found.get("left") is None:
        say(WARN, "Enter was not pressed for both sides. Retry.")
        return
    dz = round((found["right"] + found["left"]) / 2)
    say(OK, f"The wheels start to turn at {found['right']:.0f} % (right) and {found['left']:.0f} % (left).")
    print(f"       steer_min = {dz}  (every steering command will start from {dz} % from straight)")
    if dz <= 4:
        print("       Small dead zone: steer_min is not needed for this car.")
    if write and car_name:
        from src.car.profile import CARS_DIR, write_values
        path = write_values(car_name, {"steer_min": str(dz)}, cars_dir or CARS_DIR)
        print(f"       Written to {path} (this car's calibration).")
    elif write:
        say(WARN, "Unknown car (not on its WiFi?): not written. Use --car NAME.")


def latency_test(src: LatestFrameSource, flips: int = 8, prompt: bool = True) -> list[float]:
    """Flash the laptop screen black/white; the car's camera watches it; time until the video changes.
    Returns the measured delays in seconds."""
    if prompt:
        print("\n--- Latency test: point the car's camera at this laptop's screen (close, filling the view) ---")
        input("       Press Enter to start (a black/white window will flash)...")
    win = "LATENCY TEST - point the camera here"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.setWindowProperty(win, cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)
    black, white = np.zeros((400, 600, 3), np.uint8), np.full((400, 600, 3), 255, np.uint8)
    delays = []
    t0_src = src._t0
    for k in range(flips + 1):
        is_white = k % 2 == 1
        cv2.imshow(win, white if is_white else black)
        cv2.waitKey(1)
        flip_t = time.perf_counter()
        base = None
        t_end = flip_t + 1.2
        while time.perf_counter() < t_end:
            cv2.waitKey(1)
            f = src.read(timeout=0.1)
            if f is None:
                continue
            h, w = f.image.shape[:2]
            v = float(f.image[h // 4: 3 * h // 4, w // 4: 3 * w // 4].mean())
            if base is None:
                base = v
                continue
            if k > 0 and abs(v - base) > 40:  # the screen change is visible in the video
                delays.append(t0_src + f.time - flip_t)
                break
        time.sleep(max(0.0, t_end - time.perf_counter()))
    cv2.destroyWindow(win)
    if not prompt:
        return delays
    if len(delays) >= 3:
        say(OK, f"Video delay: median {statistics.median(delays) * 1000:.0f} ms "
            f"(min {min(delays) * 1000:.0f}, max {max(delays) * 1000:.0f}, {len(delays)} flashes).")
        print("       Includes the screen refresh (~15 ms). Put this into the simulator as [sim] latency_frames.")
    else:
        say(FAIL, "The camera did not see the screen flashes. Point it closer at the screen and retry.")
    return delays


def ffmpeg_test(url: str, out_dir: Path, seconds: float = 8.0) -> None:
    """Can the ffmpeg program receive the car's stream? (No flashing, no input.) For each transport: how many
    frames arrive in `seconds`, and ffmpeg's own messages saved to ffmpeg_<transport>.log in the run folder.
    The car's lights stay steady blue while a stream is really flowing."""
    import subprocess
    import threading

    from src.car.video import ffmpeg_command, find_ffmpeg

    print("\n--- ffmpeg reader test (the car does not move) ---")
    exe = find_ffmpeg()
    if exe is None:
        say(FAIL, "ffmpeg not found: pip install imageio-ffmpeg")
        return
    say(OK, f"ffmpeg: {exe}")
    size = (640, 360)
    for transport in ("tcp", "udp"):
        cmd = ffmpeg_command(exe, url, size, transport)
        cmd[cmd.index("-loglevel") + 1] = "info"
        log = out_dir / f"ffmpeg_{transport}.log"
        frames, t0 = [0], time.perf_counter()
        with open(log, "wb") as err:
            proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=err, stdin=subprocess.DEVNULL, bufsize=0)

            def count():
                n = size[0] * size[1] * 3
                while True:
                    chunk = proc.stdout.read(n)
                    if not chunk:
                        return
                    frames[0] += len(chunk) / n

            th = threading.Thread(target=count, daemon=True)
            th.start()
            th.join(timeout=seconds)
            proc.kill()
            th.join(timeout=2)
        got = int(frames[0])
        if got > 0:
            say(OK, f"ffmpeg over {transport.upper()}: {got} frames in {seconds:.0f} s ({got / seconds:.1f} fps)")
        else:
            say(FAIL, f"ffmpeg over {transport.upper()}: no frames in {seconds:.0f} s - see {log}")
            if transport == "udp":
                print("       UDP video packets come IN to the laptop: Windows Firewall may block them for ffmpeg")
                print("       (look for an 'allow access' window, allow Private networks), or use TCP.")
        time.sleep(1.0)


LATENCY_VARIANTS = [  # (label, LatestFrameSource keyword arguments)
    ("opencv, old options", dict(backend="opencv", transport="", low_delay=False)),
    ("opencv, low delay", dict(backend="opencv", transport="", low_delay=True)),
    ("opencv, low delay, UDP", dict(backend="opencv", transport="udp", low_delay=True)),
    ("opencv, low delay, TCP", dict(backend="opencv", transport="tcp", low_delay=True)),
    ("ffmpeg pipe 640, UDP", dict(backend="ffmpeg", transport="udp", scale_width=640)),
    ("ffmpeg pipe 640, TCP", dict(backend="ffmpeg", transport="tcp", scale_width=640)),
]


def latency_compare(url: str, car_name: str | None, write: bool, flips: int = 12) -> None:
    """Measure the video delay with every way of reading the stream; print (and save) the best."""
    from src.car.video import find_ffmpeg

    print("\n--- Latency comparison: point the car's camera at this laptop's screen (close, filling the view) ---")
    if find_ffmpeg() is None:
        print("       ffmpeg not found: the 'ffmpeg pipe' variants are skipped (pip install imageio-ffmpeg).")
    input("       Press Enter to start (each variant flashes the screen for ~15 s)...")
    results = []
    for label, kw in LATENCY_VARIANTS:
        if kw["backend"] == "ffmpeg" and find_ffmpeg() is None:
            continue
        try:
            src = LatestFrameSource(url, open_timeout=5, **kw)
        except ConnectionError as e:
            say(WARN, f"{label}: cannot open ({e})")
            continue
        try:
            if src.read(timeout=6.0) is None:  # no video at all: skip instead of flashing for nothing
                say(WARN, f"{label:26s} no video arrived in 6 s (try check_car.py --ffmpeg-test)")
                continue
            time.sleep(1.0)  # let the stream settle
            delays = latency_test(src, flips=flips, prompt=False)
            fps = src.fps
        finally:
            src.close()
        if len(delays) >= 3:
            med = statistics.median(delays) * 1000
            results.append((med, label, kw))
            say(OK, f"{label:26s} median {med:4.0f} ms  (min {min(delays) * 1000:.0f}, max {max(delays) * 1000:.0f},"
                    f" {len(delays)} flashes, {fps:.0f} fps)")
        else:
            say(WARN, f"{label:26s} the camera did not see the flashes")
    if not results:
        say(FAIL, "No variant measured. Point the camera closer at the screen and retry.")
        return
    med, label, kw = min(results)
    say(OK, f"Fastest: {label} ({med:.0f} ms).")
    values = {"video_backend": f'"{kw["backend"]}"', "rtsp_transport": f'"{kw["transport"]}"',
              "video_low_delay": "true" if kw.get("low_delay", True) else "false"}
    print("       For this car: " + ", ".join(f"{k} = {v}" for k, v in values.items()))
    if write and car_name:
        from src.car.profile import CARS_DIR, write_values
        print(f"       Written to {write_values(car_name, values, CARS_DIR)}")
    elif write:
        say(WARN, "Unknown car (not on its WiFi?): not written. Use --car NAME.")


def live_view(src: LatestFrameSource, full_cfg, out_dir: Path) -> None:
    print("\n--- Live view (the car does NOT move). Q to quit, P to save a picture ---")
    pipe = Pipeline(full_cfg)
    first = True
    while True:
        f = src.read(timeout=8.0 if first else 1.0)
        if f is None:
            print("       Video stopped.")
            break
        res = pipe.step(f.image, 1 / 25, fps=src.fps, extra="CHECK - car does not move", show_lines=True)
        if first:
            open_window("check_car - live view (Q to quit)", res.overlay.shape)
            first = False
        cv2.imshow("check_car - live view (Q to quit)", res.overlay)
        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27):
            break
        if key == ord("p"):
            name = out_dir / f"picture_{int(time.time() * 10)}.jpg"
            cv2.imwrite(str(name), f.image)
            print(f"       Saved {name}")
    cv2.destroyAllWindows()


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", help="config TOML file (default: config.toml)")
    ap.add_argument("--video", help="use this video file / URL instead of the car's camera (testing)")
    ap.add_argument("--seconds", type=float, default=3.0, help="how long to measure the video")
    ap.add_argument("--view", action="store_true")
    ap.add_argument("--steer-test", action="store_true")
    ap.add_argument("--drive-test", type=float, metavar="SPEED")
    ap.add_argument("--throttle-test", action="store_true", help="find the smallest throttle that moves the car")
    ap.add_argument("--steer-deadzone", action="store_true", help="find the steering dead zone (car lifted)")
    ap.add_argument("--write", action="store_true", help="with --throttle-test / --steer-deadzone: save in this car's file")
    ap.add_argument("--car", help="car name (its WiFi name); default: the WiFi the laptop is connected to")
    ap.add_argument("--latency", action="store_true")
    ap.add_argument("--ffmpeg-test", action="store_true",
                    help="can the ffmpeg reader receive the stream? (TCP and UDP, logs saved in the run folder)")
    ap.add_argument("--latency-compare", action="store_true",
                    help="measure the video delay with every way of reading the stream (use --write to save the best)")
    args = ap.parse_args()
    full = load_config(args.config)
    car_name = args.car if args.video else choose_car(args.car)
    profile = apply_profile(full, car_name)  # this car's calibration (cars/<wifi>.toml) + its camera model
    cfg = full.car
    if args.video:  # no car: keep commands on this computer
        cfg.ip, cfg.control_port = "127.0.0.1", 23458
    out_dir = new_run_dir("recordings", "check")
    sys.stdout = Tee(out_dir / "check_log.txt")
    print(f"Log and pictures: {out_dir}")
    print(describe(car_name, profile))
    if car_name:  # so calibrate_camera.py knows which car these pictures belong to, even offline later
        (out_dir / CAR_FILE).write_text(car_name, encoding="utf-8")

    if not args.video:
        check_network(cfg)
    src = check_video(args.video or cfg.video_url, video_source_args(cfg), args.seconds, out_dir, full)
    check_commands(cfg)
    try:
        if args.steer_test:
            steer_test(cfg)
        if args.drive_test is not None:
            drive_test(cfg, args.drive_test)
        if args.throttle_test:
            throttle_test(cfg, car_name, args.write)
        if args.steer_deadzone:
            steer_deadzone_test(cfg, car_name, args.write)
        if src and args.latency:
            latency_test(src)
        if src and args.ffmpeg_test:
            src.close()  # one stream at a time
            src = None
            time.sleep(1.0)
            ffmpeg_test(args.video or cfg.video_url, out_dir)
        if src and args.latency_compare:
            src.close()  # one stream at a time
            src = None
            latency_compare(args.video or cfg.video_url, car_name, args.write)
        if src and args.view:
            live_view(src, full, out_dir)
    finally:
        if src:
            src.close()
    print("\nDone.")


if __name__ == "__main__":
    main()
