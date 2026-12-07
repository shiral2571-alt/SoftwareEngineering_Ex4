"""Keyboard driving in the simulator."""

import numpy as np

from src.config import Config, SimConfig
from src.control.controller import Command
from src.control.manual import LEFT, UP, ManualDriver
from src.core.pipeline import Pipeline
from src.sim.simulator import Simulator
from src.sim.track import Track


def test_steering_keys_and_return_to_straight():
    d = ManualDriver(steer_step=15)
    d.handle_key(ord("d"))
    d.handle_key(ord("d"))
    assert d.command(0.04).wheel == 80
    d.handle_key(LEFT.copy().pop())  # arrow key: straight to the left side
    assert d.command(0.04).wheel == 35
    for _ in range(25):  # no steering key for 1 s: back to straight
        cmd = d.command(0.04)
    assert cmd.wheel == 50


def test_speed_keys_are_sticky_and_space_stops():
    d = ManualDriver(speed_step=10)
    for _ in range(3):
        d.handle_key(ord("w"))
    d.handle_key(UP.copy().pop())
    assert d.command(0.04).speed == 40
    d.handle_key(ord("s"))
    assert d.command(1.0).speed == 30  # speed does not decay
    d.handle_key(ord(" "))
    assert d.command(0.04).speed == 0


def test_other_keys_are_not_driving_keys():
    d = ManualDriver()
    assert not d.handle_key(ord("m"))
    assert not d.handle_key(-1)


def test_pipeline_override_drives_the_car_but_still_suggests():
    cfg = Config()
    sim = Simulator(Track.make("oval"), SimConfig(noise=0), cfg.vision, seed=0)
    sim.reset(start_index=0, reverse=False)
    pipe = Pipeline(cfg)
    res = pipe.step(sim.render(), 0.04, override=Command(wheel=100, speed=30))
    assert (res.command.wheel, res.command.speed) == (100, 30)
    assert res.suggested is not None and res.suggested.wheel != 100
    assert isinstance(res.overlay, np.ndarray)
