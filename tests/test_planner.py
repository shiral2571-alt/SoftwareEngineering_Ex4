"""Turn planner (src/control/planner.py): remembers the line, predicts the car, tries many steering plans.
FR-11, FR-13. A tiny car model closes the loop: no pictures needed."""

import math

import numpy as np
import pytest

from src.config import ControlConfig
from src.control.controller import Controller
from src.control.planner import TurnPlanner, _resample
from src.vision.lane_detector import DASHED, EDGES, HOLD, LOST, LaneResult

DT = 0.04


def cfg(**kw):
    return ControlConfig(planner=True, max_speed=40.0, steer_min=0.0, **kw)


def lane(points, mode=DASHED, solids=(), dashes=()):
    p = [(float(x), float(z)) for x, z in points]
    return LaneResult(path=[(100.0, 100.0)] * len(p), path_ground=p, mode=mode, confidence=0.9 if p else 0.0,
                      surface="board", origin=(320.0, 240.0), frame_size=(640, 480), roi_top_y=100, num_dashes=len(p),
                      camera=(320.0, 180.0, 300.0), solids=[np.array(s, float) for s in solids],
                      dashes=[np.array(d, float) for d in dashes])


NOTHING = lane([], LOST)


def straight(x=0.0, far=8.0):
    return lane([(x, z) for z in np.arange(1.5, far, 0.5)])


def corner(side=1.0, at=4.0, length=4.0):
    """A tight corner (radius 1 h) that starts `at` h ahead of the camera."""
    a = np.linspace(0, math.pi / 2, 5)
    return lane([(0.0, z) for z in np.arange(1.0, at, 0.5)]
                + [(side * (1 - math.cos(t)), at + math.sin(t)) for t in a]
                + [(side * (1 + x), at + 1.0) for x in np.arange(0.5, length, 0.5)])


def warm_up(c, picture, frames=15):
    for _ in range(frames):
        cmd = c.update(picture, DT, 0.0)
    return cmd


def drive(c, line, seconds, see=lambda t, pts: True, speed_factor=1.0):
    """Drive a model car (circles, delay and speed of the config) along `line` (floor points).
    `see(t, points)` = does the camera see the line now? -> the biggest distance from the line."""
    k = c.cfg
    pos, yaw, v, worst = np.array([0.0, 0.0]), 0.0, 0.0, 0.0
    queue = [(50.0, 0.0)] * round(k.command_delay / DT)
    turned = 0.0
    for i in range(int(seconds / DT)):
        fw, right = np.array([math.sin(yaw), math.cos(yaw)]), np.array([math.cos(yaw), -math.sin(yaw)])
        q = np.stack([(line - pos) @ right, (line - pos) @ fw - k.axle_to_camera], axis=1)
        ok = (q[:, 1] > 1.0) & (q[:, 1] < 8.0) & (np.abs(q[:, 0]) < 0.9 * (q[:, 1] + k.axle_to_camera))
        ok &= np.arange(len(q)) < np.argmin(np.hypot(*q.T)) + 100  # not the other side of the track
        seen = q[ok]
        cmd = c.update(lane(seen) if len(seen) > 3 and see(i * DT, seen) else NOTHING, DT, math.degrees(turned))
        queue.append((cmd.wheel, cmd.speed))
        wheel, speed = queue.pop(0)
        v += (speed / 100 * k.car_speed_full * speed_factor - v) * DT / 0.3
        share = (wheel - 50) / 50
        turned = v * DT * share / (k.turn_radius_right if share >= 0 else k.turn_radius_left)
        yaw += turned
        pos = pos + v * DT * np.array([math.sin(yaw), math.cos(yaw)])
        worst = max(worst, float(np.min(np.hypot(*(line - pos).T))))
    return worst


def square_line(side, before=10.0, after=30.0, radius=1.0):
    """Straight, a tight 90 deg corner, straight."""
    a = np.linspace(0, math.pi / 2, 10)
    bend = np.stack([side * radius * (1 - np.cos(a)), before + radius * np.sin(a)], axis=1)
    return np.vstack([[(0.0, z) for z in np.arange(-3, before, 0.1)], bend,
                      [(side * (radius + x), before + radius) for x in np.arange(0.1, after, 0.1)]])


def test_straight_line_drives_straight_at_the_limit():
    cmd = warm_up(Controller(cfg()), straight())
    assert cmd.wheel == 50 and cmd.speed == pytest.approx(40)


@pytest.mark.parametrize("side", [1.0, -1.0])
def test_steers_toward_the_line(side):
    assert (warm_up(Controller(cfg()), straight(1.2 * side)).wheel - 50) * side > 5


@pytest.mark.parametrize("side", [1.0, -1.0])
def test_turns_in_before_the_corner_and_slows_down(side):
    c = Controller(cfg())
    far = warm_up(c, corner(side, at=9.0))
    near = Controller(cfg())
    cmd = warm_up(near, corner(side, at=2.0), frames=8)
    assert abs(far.wheel - 50) < 15
    assert (cmd.wheel - 50) * side >= 35 and cmd.speed < 40


@pytest.mark.parametrize("side", [1.0, -1.0])
def test_drives_a_tight_corner_inside_the_road(side):
    # the corner's radius (1 h) is far below the car's circle (3.7 / 5.3 h): it must start early
    assert drive(Controller(cfg()), square_line(side), 4.5) < 1.8  # h; half the road is 1.83


def test_remembers_a_corner_the_camera_lost():
    """Car 2026-12-23: corners were seen only in some frames, then slid under the camera."""
    c = cfg()
    blind = lambda t, pts: t < 0.6 or t % 0.4 < 0.05  # after the start one picture in ten
    assert drive(Controller(c), square_line(1.0), 4.0, see=blind) < 1.83


def test_an_old_picture_does_not_steer():
    """Car 2026-12-23 at 50 %: a frozen HOLD line locked the wheel and the car left the board."""
    c = Controller(cfg())
    warm_up(c, straight())
    held = lane(corner(-1.0, at=2.5).path_ground, HOLD)
    assert all(abs(c.update(held, DT, 0.0).wheel - 50) < 10 for _ in range(8))


def test_a_wrong_solid_line_guess_does_not_steer():
    """Calibrated simulator: the "edges" guess is often 10 cm wrong; it must not replace remembered dashes."""
    c = Controller(cfg())
    warm_up(c, straight())
    wrong = lane([(-3.0, z) for z in np.arange(1.5, 8.0, 0.5)], EDGES)
    assert all(abs(c.update(wrong, DT, 0.0).wheel - 50) < 10 for _ in range(8))


def test_one_wrong_picture_is_ignored_but_a_steady_new_line_is_followed():
    c = Controller(cfg())
    warm_up(c, straight())
    assert abs(c.update(straight(2.5), DT, 0.0).wheel - 50) < 10
    assert abs(warm_up(c, straight(2.5), frames=c.cfg.memory_jump_frames - 5).wheel - 50) < 10  # the next road, seen for a while
    assert warm_up(c, straight(2.5), frames=12).wheel > 60


def test_solid_line_continues_the_memory_around_a_corner():
    """Only the outer solid line is visible in the corner: half a road beside it runs the middle line."""
    c = cfg()
    half = c.road_half_width
    middle = square_line(1.0, before=5.0, after=6.0, radius=2.0)
    outer = square_line(1.0, before=5.0, after=6.0, radius=2.0 + half) + [-half, 0.0]
    con = Controller(c)
    con.update(lane([(0.0, z) for z in np.arange(1.0, 4.5, 0.5)]), DT, 0.0)
    con.update(lane([], LOST, solids=[outer[outer[:, 1] > 1.0] - [0.0, 0.0]]), DT, 0.0)
    p = con.planner.path - [0.0, c.axle_to_camera]
    far = p[p[:, 0] > 2.5]
    assert len(far) and max(np.min(np.hypot(*(middle - q).T)) for q in far) < 0.8


def test_prediction_moves_the_car_by_the_delay():
    c = Controller(cfg())
    warm_up(c, straight(), frames=40)
    x, z, yaw, _, speed = c.planner._predict()
    assert speed == pytest.approx(0.4 * c.cfg.car_speed_full, rel=0.05)
    assert z == pytest.approx(speed * c.cfg.command_delay, rel=0.1) and abs(x) < 0.05 and abs(yaw) < 0.02


def test_no_line_at_all_backs_up_and_reset_forgets():
    c = Controller(cfg())
    warm_up(c, straight())
    notes = [c.update(NOTHING, DT, 0.0) for _ in range(60)]
    assert any(n.speed < 0 for n in notes)  # FR-13: the lost-line recovery still works
    c.reset()
    assert c.planner.path is None


def test_weak_side_and_dead_zone_reach_full_lock():
    c = Controller(cfg())
    c.cfg.steer_min = 10.0
    p = c.planner
    assert p._wheel(1.0) == 100 and p._wheel(-1.0) == 0 and p._wheel(0.0) == 50
    assert p._wheel(0.1) >= 60 and p._share(p._wheel(-0.5)) == pytest.approx(-0.5)


def test_fast_enough_for_the_camera():
    import time
    c = Controller(cfg())
    warm_up(c, corner())
    t = time.perf_counter()
    warm_up(c, corner(), frames=20)
    assert (time.perf_counter() - t) / 20 < 0.04  # one picture every 40 ms (typical: 6 ms)


def test_solid_lines_correct_a_memory_that_runs_straight_through_a_corner():
    """Calibrated simulator, all failures left at the end: the memory went on straight where the road bends."""
    c = cfg()
    half = c.road_half_width
    middle = square_line(1.0, before=6.0, after=6.0, radius=2.0)
    outer = square_line(1.0, before=6.0, after=6.0, radius=2.0 + half) + [-half, 0.0]
    con = Controller(c)
    con.update(straight(far=11.0), DT, 0.0)  # wrong: too long, no corner
    seen = outer[(outer[:, 1] > 1.5)][:: 3]
    con.update(lane([], LOST, solids=[seen]), DT, 0.0)
    p = con.planner.path - [0.0, c.axle_to_camera]
    ahead = p[p[:, 1] > 1.0]
    assert max(np.min(np.hypot(*(middle - q).T)) for q in ahead) < 1.0
    assert ahead[-1, 0] > 2.5  # it turns right now


def test_a_stopped_car_does_not_move_in_the_memory():
    """Before Start the pipeline runs on the live picture, but nothing is sent to the car."""
    from src.config import Config
    from src.core.pipeline import Pipeline
    k = Config()
    k.control = cfg()
    p = Pipeline(k)
    picture = np.full((360, 640, 3), 200, np.uint8)
    p.detector.detect = lambda img: straight()
    for _ in range(30):
        p.step(picture, DT, moving=False)
    assert p.controller.planner._speed == 0
    for _ in range(30):
        p.step(picture, DT)
    assert p.controller.planner._speed > 5


def test_car_file_switches_the_planner_on(tmp_path):
    from src.car import profile
    from src.config import Config
    profile.write_values("WL_FPV_CAR_1", {"planner": "true", "turn_radius_left": "5.0", "gyro_scale": "1.2",
                                                "min_line_contrast": "20"}, tmp_path)
    k = Config()
    assert not k.control.planner  # videos and the simulator keep the old rules
    profile.apply_profile(k, "WL_FPV_CAR_1", tmp_path)
    assert k.control.planner and k.control.turn_radius_left == 5.0 and k.control.gyro_scale == 1.2
    assert k.vision.min_line_contrast == 20 and Config().vision.min_line_contrast == 40
    assert k.control.turn_radius_right == Config().control.turn_radius_right  # not measured: default


def hairpin_exit(side=1.0, radius=2.7):
    """Middle line of a U-turn seen from inside it: the bend goes on around the car, then runs straight back."""
    a = np.radians(np.arange(0, 120, 4))  # the car has turned about a third of the way
    bend = np.stack([side * radius * (1 - np.cos(a)), 1.0 + radius * np.sin(a)], axis=1)
    t = a[-1]
    way = np.array([side * math.sin(t), math.cos(t)])
    return np.vstack([bend, [bend[-1] + way * s for s in np.arange(0.2, 7.0, 0.2)]])


@pytest.mark.parametrize("side", [1.0, -1.0])
def test_solid_line_ahead_of_the_memory_continues_it_out_of_a_hairpin(side):
    """Hairpin board: the outer line is seen again beyond the end of the memory. Before, it was ignored, the memory
    ran out and the car took the neighbouring road."""
    c = cfg()
    middle = hairpin_exit(side)
    d = np.gradient(middle, axis=0)
    d /= np.hypot(*d.T)[:, None]
    outer = middle - side * c.road_half_width * np.stack([d[:, 1], -d[:, 0]], axis=1)
    known, exit_line = middle[:20], outer[34:]  # a gap of ~2.5 h between what is remembered and what is seen
    for gap, longer in ((0.0, False), (c.memory_gap, True)):
        con = Controller(cfg(memory_gap=gap))
        con.update(lane(known), DT, 0.0)
        before = con.planner.path[-1].copy()
        con.update(lane([], LOST, solids=[exit_line]), DT, 0.0)
        p = con.planner.path
        assert (float(np.hypot(*(p[-1] - before))) > 3.0) == longer
        if longer:
            floor = p[p[:, 1] > 1.5] - [0.0, c.axle_to_camera]
            assert max(np.min(np.hypot(*(middle - q).T)) for q in floor) < 1.0


def test_a_solid_line_across_the_road_or_of_another_road_does_not_continue_the_memory():
    c = cfg()
    across = [(x, 7.0) for x in np.arange(-3.0, 3.0, 0.2)]
    other_road = [(5.0, z) for z in np.arange(6.0, 10.0, 0.2)]
    for solid in (across, other_road):
        con = Controller(c)
        con.update(straight(far=4.0), DT, 0.0)
        con.update(lane([], LOST, solids=[solid]), DT, 0.0)
        assert con.planner.path[-1, 1] < 6.0


def test_only_the_wrong_start_of_a_seen_line_is_cut_off():
    c = cfg()
    con = Controller(c)
    con.update(straight(), DT, 0.0)
    wrong_start = [(1.8, 1.5), (1.6, 2.0)] + [(0.0, z) for z in np.arange(2.5, 8.0, 0.5)]
    con.update(lane(wrong_start), DT, 0.0)
    assert np.abs(con.planner.path[:, 0]).max() < 0.6


@pytest.mark.parametrize("limit, slowest", [(30.0, 30.0), (33.0, 33.0), (40.0, 33.2), (50.0, 41.5)])
def test_a_slow_car_keeps_enough_power_in_a_turn_but_never_exceeds_the_limit(limit, slowest):
    """Car, 2026-12-23: full lock at 25 % turned 9-15 deg/s and often stood still; at 33 % ~50 deg/s."""
    c = Controller(cfg(plan_turn_min=33.0))
    c.set_speed_limit(limit)
    speeds = [c.update(corner(at=2.5), DT, 0.0).speed for _ in range(20)]
    assert max(speeds) <= limit
    assert min(speeds) == pytest.approx(slowest, abs=0.6)


def hairpin(side, radius, before=5.0):
    t = np.linspace(0, math.pi, 40)
    bend = np.stack([side * radius * (1 - np.cos(t)), before + radius * np.sin(t)], axis=1)
    return _resample(np.vstack([[0.0, 0.0], bend]))


@pytest.mark.parametrize("side", [1.0, -1.0])
def test_swing_enters_a_tight_bend_from_its_outside_only_when_switched_on(side):
    line = hairpin(side, 2.0)
    assert TurnPlanner(cfg())._swing_out(line) is line  # off by default
    p = TurnPlanner(cfg(plan_swing=1.2))
    moved = p._swing_out(line)
    assert moved[4, 0] == pytest.approx(-side * 1.2, abs=0.05)  # the straight before the bend: to the outside
    assert np.allclose(moved[-8:], line[-8:])  # the bend itself stays
    assert p._swing_out(line[:-18])[4, 0] == pytest.approx(-side * 1.2, abs=0.05)  # its far end flickers: goes on
    p.reset()
    wide = hairpin(side, 7.0)
    assert np.allclose(p._swing_out(wide), wide)  # the car can follow this one
    assert np.allclose(p._swing_out(straight_points()), straight_points())


def straight_points():
    return np.stack([np.zeros(30), np.arange(30) * 0.25], axis=1)


# ---------------------------------------------------------------- backing up in a bend (--back-up)
def drive_hairpin(side, back, radius=2.5, seconds=9.0):
    """A bend much tighter than the car's circle -> (biggest distance from the line, commands)."""
    bend = hairpin(side, radius, before=8.0)
    out = bend[-1] + np.stack([np.zeros(260), -np.arange(1, 261) * 0.25], axis=1)
    c = Controller(cfg(plan_back=back))
    c.set_speed_limit(36)
    sent, update = [], c.update
    c.update = lambda *a: (sent.append(update(*a)), sent[-1])[1]
    return drive(c, np.vstack([bend, out]), seconds), sent


@pytest.mark.parametrize("side", [1.0, -1.0])
def test_backs_up_in_a_bend_it_cannot_make_in_one_go(side):
    wide, plain = drive_hairpin(side, back=False)
    close, sent = drive_hairpin(side, back=True)
    assert not any("BACK UP" in s.note for s in plain)  # off by default
    assert any(s.speed < 0 and "BACK UP" in s.note for s in sent)
    assert close < wide - 0.3
    for a, b in zip(sent, sent[1:]):  # never straight from forward to backward or back: stand still in between
        if "BACK UP" in a.note + b.note:
            assert a.speed * b.speed >= 0
        assert b.speed >= 0 or b.allow_reverse


@pytest.mark.parametrize("line", [np.stack([np.zeros(200), np.arange(200) * 0.25], axis=1),
                                  hairpin(1.0, 7.0, before=8.0)])
def test_does_not_back_up_where_the_car_can_drive_on(line):
    c = Controller(cfg(plan_back=True))
    sent, update = [], c.update
    c.update = lambda *a: (sent.append(update(*a)), sent[-1])[1]
    drive(c, line, 5.0)
    assert min(s.speed for s in sent) > 0


def test_losing_the_line_cancels_a_back_up():
    p = TurnPlanner(cfg(plan_back=True))
    p._back, p.drive = ["back", 1.0, 2.5, 0.0, -2.5], -1
    assert p.update(NOTHING, DT, 0.0) is None  # the lost-line recovery takes over
    assert p._back is None and p.drive == 1


def test_gives_up_backing_up_when_the_car_does_not_move():
    c = Controller(cfg(plan_back=True))
    c.set_speed_limit(36)
    p, picture = c.planner, lane(hairpin(1.0, 1.2, before=1.5) - [0.0, c.cfg.axle_to_camera])
    starts, before = 0, 1
    for _ in range(500):  # 20 s of the same picture, whatever is commanded
        c.update(picture, DT, 0.0)
        p._progress = p._odo + p._ahead  # no progress
        starts += p.drive == 0 and before == 1
        before = p.drive
    assert 1 <= starts <= c.cfg.plan_back_tries
