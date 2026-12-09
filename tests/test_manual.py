"""Keyboard driving: hold W/S to drive forward/backward, hold A/D to steer (sim and real car)."""

import time

import numpy as np

from src.config import Config, SimConfig
from src.control.controller import Command
from src.control.manual import DOWN, LEFT, UP, KeyReader, ManualDriver, key_name
from src.core.pipeline import Pipeline
from src.sim.simulator import Simulator
from src.sim.track import Track


class Held:
    """Fake keyboard: the set of keys held right now."""

    def __init__(self, *names):
        self.names = set(names)

    def down(self, name):
        return name in self.names


def test_w_drives_forward_only_while_held_at_the_limit():
    d = ManualDriver()
    assert d.command(0.04, Held("w"), speed_limit=40).speed == 40
    assert d.command(0.04, Held(), speed_limit=40).speed == 0  # released: stop


def test_s_drives_backward_while_held():
    d = ManualDriver(reverse_speed=40)
    cmd = d.command(0.04, Held("s"), speed_limit=70)
    assert cmd.speed == -40 and "REVERSE" in cmd.note
    assert d.command(0.04, Held("s"), speed_limit=20).speed == -20  # never faster than the limit
    assert d.command(0.04, Held(), speed_limit=70).speed == 0


def test_steering_while_held_returns_to_straight():
    d = ManualDriver(steer_rate=250, return_rate=300, max_steer=50)
    for _ in range(10):  # hold D for 0.4 s
        cmd = d.command(0.04, Held("d"), 50)
    assert cmd.wheel == 100
    for _ in range(10):  # released
        cmd = d.command(0.04, Held(), 50)
    assert cmd.wheel == 50
    for _ in range(3):
        cmd = d.command(0.04, Held("a"), 50)
    assert cmd.wheel < 50


def test_key_names_letters_and_arrows():
    assert key_name(ord("W")) == "w" and key_name(next(iter(UP))) == "w"
    assert key_name(next(iter(DOWN))) == "s" and key_name(next(iter(LEFT))) == "a"
    assert key_name(ord("+")) == "+" and key_name(-1) == ""


def test_key_reader_fallback_holds_briefly_after_each_press():
    k = KeyReader(use_os=False, hold_timeout=0.1)
    k.feed(ord("w"))
    assert k.down("w") and not k.down("s")
    time.sleep(0.15)
    assert not k.down("w")  # no auto-repeat came: the key was released


def test_pipeline_override_drives_the_car_but_still_suggests():
    cfg = Config()
    sim = Simulator(Track.make("oval"), SimConfig(noise=0), cfg.vision, seed=0)
    sim.reset(start_index=0, reverse=False)
    pipe = Pipeline(cfg)
    res = pipe.step(sim.render(), 0.04, override=Command(wheel=100, speed=30))
    assert (res.command.wheel, res.command.speed) == (100, 30)
    assert res.suggested is not None and res.suggested.wheel != 100
    assert isinstance(res.overlay, np.ndarray)


def test_simulated_car_reverses():
    sim = Simulator(Track.make("oval"), SimConfig(noise=0, latency_frames=0), Config().vision, seed=0)
    sim.reset(start_index=0, reverse=False)
    x0 = sim.center.copy()
    for _ in range(25):
        sim.step(50, -40)
    assert sim.speed < 0
    assert sim.stats.progress < 0  # moved backward along the track
    assert np.hypot(*(sim.center - x0)) > 1
