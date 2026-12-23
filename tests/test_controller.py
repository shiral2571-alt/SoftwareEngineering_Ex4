"""Controller (SRS FR-11 .. FR-13, NFR-5)."""

import math

import numpy as np
import pytest

from src.config import ControlConfig
from src.control.controller import STRAIGHT, Controller, target_point
from src.vision.lane_detector import DASHED, LOST, LaneResult


def lane_to(x, z=6.0, mode=DASHED):
    """A straight middle line from the car to the floor point (x, z), in h."""
    ground = [(x * t, z * t) for t in (0.3, 0.6, 1.0, 1.3)]
    return LaneResult(path=[], path_ground=ground, mode=mode, confidence=1, surface="board",
                      origin=(240, 270), frame_size=(480, 270), roi_top_y=150, camera=(240, 135, 288))


def lost_lane():
    return LaneResult(path=[], path_ground=[], mode=LOST, confidence=0, surface="board", origin=(240, 270),
                      frame_size=(480, 270), roi_top_y=150)


def test_straight_line_gives_straight_wheel():
    cmd = Controller(ControlConfig()).update(lane_to(0.0), 0.04)
    assert cmd.wheel == STRAIGHT
    assert cmd.target is not None


def test_line_to_the_right_steers_right_and_slows_down():
    cfg = ControlConfig()
    straight = Controller(cfg).update(lane_to(0.0), 0.04)
    right = Controller(cfg).update(lane_to(1.0), 0.04)
    left = Controller(cfg).update(lane_to(-1.0), 0.04)
    assert right.wheel > STRAIGHT > left.wheel
    assert right.wheel - STRAIGHT == STRAIGHT - left.wheel
    assert right.speed < straight.speed


def test_commands_stay_in_range():
    cfg = ControlConfig()
    for x in (-50, -3, 0, 3, 50):
        cmd = Controller(cfg).update(lane_to(x), 0.04)
        assert 0 <= cmd.wheel <= 100
        assert cfg.min_speed <= cmd.speed <= cfg.max_speed


def test_lost_line_searches_toward_last_side_then_stops():
    ctl = Controller(ControlConfig(lost_mode="circle", search_speed=20, search_wheel=35, search_time=0.25))
    ctl.update(lane_to(-1.0), 0.04)  # line was last seen on the left
    first = ctl.update(lost_lane(), 0.1)
    assert first.speed == 20 and first.wheel == STRAIGHT - 35
    assert "SEARCHING" in first.note
    ctl.update(lost_lane(), 0.1)
    stopped = ctl.update(lost_lane(), 0.1)
    assert stopped.speed == 0 and "STOPPED" in stopped.note


def test_search_ends_when_the_line_is_found_again():
    ctl = Controller(ControlConfig(lost_mode="circle", search_time=0.2))
    ctl.update(lost_lane(), 0.1)
    ctl.update(lost_lane(), 0.15)
    back = ctl.update(lane_to(0.0), 0.04)
    assert back.speed > 0 and back.note == ""
    assert ctl.update(lost_lane(), 0.1).speed > 0  # the search timer started again


def test_target_point_picks_first_point_far_enough():
    path = [(0, 1), (0, 3), (0, 6)]
    assert target_point(path, (0, 0), 2) == (0, 3)
    assert target_point(path, (0, 0), 50) == (0, 6)


def test_speed_limit_sets_the_real_top_speed_and_keeps_slowing_in_turns():
    ctl = Controller(ControlConfig())  # default profile: 60 % straight, 30 % sharp turns
    ctl.set_speed_limit(100)
    fast_straight = ctl.update(lane_to(0.0), 0.04).speed
    ctl2 = Controller(ControlConfig())
    ctl2.set_speed_limit(100)
    turn = ctl2.update(lane_to(3.0, z=3.0), 0.04).speed
    assert fast_straight == 100
    assert 45 <= turn < 100  # still slower in a sharp turn
    slow = Controller(ControlConfig())
    slow.set_speed_limit(20)
    assert slow.update(lane_to(0.0), 0.04).speed == 20
    assert slow.speed_limit == 20


def test_weak_left_steering_is_compensated():
    normal = Controller(ControlConfig()).update(lane_to(-1.0), 0.04)
    weak = Controller(ControlConfig(steer_strength_left=0.5)).update(lane_to(-1.0), 0.04)
    assert (50 - weak.wheel) == pytest.approx(min(50.0, 2 * (50 - normal.wheel)), abs=0.2)  # twice as hard left
    assert weak.speed <= normal.speed  # and slower, since it is closer to its limit
    right = Controller(ControlConfig(steer_strength_left=0.5)).update(lane_to(1.0), 0.04)
    assert right.wheel - 50 == pytest.approx(50 - normal.wheel, abs=0.2)  # right side unchanged


def test_steer_min_jumps_over_the_dead_zone():
    plain = Controller(ControlConfig()).update(lane_to(0.3), 0.04)
    jump = Controller(ControlConfig(steer_min=25)).update(lane_to(0.3), 0.04)
    small = abs(plain.wheel - 50)
    assert 1 < small < 25
    assert abs(jump.wheel - 50) == pytest.approx(25 + small * 25 / 50, abs=0.2)  # starts from 25 %
    assert Controller(ControlConfig(steer_min=25)).update(lane_to(0.0), 0.04).wheel == 50  # straight stays straight
    for x in (1.0, 2.0, 3.0):  # stronger errors: more steering, never beyond full lock
        hard = Controller(ControlConfig(steer_min=25, sharp_heading_deg=0)).update(lane_to(x, z=3.0), 0.04)
        soft = Controller(ControlConfig(sharp_heading_deg=0)).update(lane_to(x, z=3.0), 0.04)
        assert soft.wheel < hard.wheel <= 100


def test_lost_line_backs_up_straight_then_stops():
    ctl = Controller(ControlConfig(reverse_pause=0.2, reverse_time=0.5, reverse_speed=30))
    ctl.update(lane_to(1.0), 0.04)  # line last seen on the right
    pause = ctl.update(lost_lane(), 0.1)
    assert pause.speed == 0 and not pause.allow_reverse  # stand still first
    ctl.update(lost_lane(), 0.15)
    back = ctl.update(lost_lane(), 0.1)
    assert back.speed == -30 and back.allow_reverse and "REVERSING" in back.note
    assert back.wheel == 50  # straight back: the last line may have been a wrong one
    for _ in range(5):
        last = ctl.update(lost_lane(), 0.1)
    assert last.speed == 0 and not last.allow_reverse and "STOPPED" in last.note
    again = ctl.update(lane_to(0.0), 0.04)
    assert again.speed > 0 and not again.allow_reverse  # line back: forward again


def test_normal_driving_never_asks_to_reverse():
    for x in (-3.0, -1.0, 0.0, 1.0, 3.0):
        cmd = Controller(ControlConfig()).update(lane_to(x), 0.04)
        assert cmd.speed >= 0 and not cmd.allow_reverse


def test_reverse_counter_steer_is_optional():
    ctl = Controller(ControlConfig(reverse_pause=0.0, reverse_wheel=35))
    ctl.update(lane_to(1.0), 0.04)  # line last seen on the right
    back = ctl.update(lost_lane(), 0.1)
    assert back.speed < 0 and back.wheel == 50 - 35  # nose swings right, toward the line


def bend_lane(side=1.0, straight=3.0, after=3.0):
    """Straight ahead for `straight` h, then a 90 deg turn to `side` (+1 right)."""
    pts = [(0.0, z) for z in np.arange(2.0, 2.0 + straight, 0.5)]
    z_end = pts[-1][1]
    pts += [(side * x, z_end) for x in np.arange(0.5, after, 0.5)]
    return LaneResult(path=[], path_ground=pts, mode=DASHED, confidence=1, surface="board",
                      origin=(240, 270), frame_size=(480, 270), roi_top_y=150, camera=(240, 135, 288))


def test_corner_ahead_slows_down_then_turns_in_early_at_full_lock():
    far = Controller(ControlConfig()).update(bend_lane(1.0, straight=3.0), 0.04)
    assert "CORNER AHEAD" in far.note
    assert far.speed <= ControlConfig().corner_speed * 60 + 0.01  # slowing down before the corner
    near = Controller(ControlConfig()).update(bend_lane(1.0, straight=1.0), 0.04)
    assert near.wheel == 100 and "CORNER RIGHT" in near.note  # full lock before the line itself turns
    left = Controller(ControlConfig()).update(bend_lane(-1.0, straight=1.0), 0.04)
    assert left.wheel == 0


def test_turn_in_waits_until_a_full_lock_turn_would_end_on_the_road_after_the_bend():
    # bend 3 h ahead: a full-lock turn now would end 1.4 h before the road after the bend -> wait
    cmd = Controller(ControlConfig()).update(bend_lane(1.0, straight=1.5), 0.04)
    assert "CORNER AHEAD" in cmd.note and cmd.wheel < 100
    # the old rule (turn in at 1.6 x the turning radius from the bend) turned in already here
    old = Controller(ControlConfig(corner_lead=-1.0)).update(bend_lane(1.0, straight=1.5), 0.04)
    assert old.wheel == 100


def test_no_full_lock_toward_a_bend_while_the_line_is_off_to_the_other_side():
    # car 2026-12-22 (this line, seen 16.1 s into the drive): it ran off to the right, then bent left;
    # full lock left drove the car off the board on the inside of the bend
    lane = bend_lane(-1.0)
    lane.path_ground = [(0.4, 2.0), (1.0, 3.3), (1.2, 3.8), (1.3, 4.2), (1.5, 4.6), (1.5, 4.8), (1.5, 5.0),
                        (1.5, 5.2), (1.3, 5.5)]
    cmd = Controller(ControlConfig(steer_strength_left=0.8)).update(lane, 0.04)  # as our car
    assert cmd.wheel > 50  # back toward the line first
    old = Controller(ControlConfig(steer_strength_left=0.8, corner_lead=-1.0)).update(lane, 0.04)
    assert old.wheel == 0


def test_full_lock_while_the_line_just_ahead_points_far_to_one_side():
    # car 2026-12-22 hairpin: the first 2 h of the line pointed 45-65 deg right (>= 55 for 0.6 s), the wheel stayed at 62-80 %
    c = Controller(ControlConfig())
    cmd = c.update(lane_to(5.0, z=3.0), 0.04)  # the line ahead points ~59 deg right
    assert cmd.wheel == 100 and "IN BEND RIGHT" in cmd.note
    assert c.update(lane_to(0.3), 0.04).wheel < 100  # not committed: lets go when the line points ahead again
    off = Controller(ControlConfig(sharp_heading_deg=0, sharp_from=0)).update(lane_to(5.0, z=3.0), 0.04)
    assert off.wheel < 100


def test_weak_side_turns_in_earlier():
    c = Controller(ControlConfig(steer_strength_left=0.5))
    assert c._turn_radius(-1) > c._turn_radius(1)  # weaker steering = bigger circle = start sooner


def test_corners_can_be_switched_off():
    cmd = Controller(ControlConfig(corners=False, sharp_heading_deg=0)).update(bend_lane(1.0, straight=1.0), 0.04)
    assert "CORNER" not in cmd.note and cmd.wheel < 100


def test_committed_corner_keeps_full_lock_when_the_line_is_unclear():
    """Pink-board hairpins: mid-turn the line is lost or wrong, but the car must keep turning."""
    c = Controller(ControlConfig(corner_commit=True))
    assert c.update(bend_lane(1.0, straight=1.0), 0.04).wheel == 100
    for lane in (lost_lane(), lane_to(-2.0), lane_to(3.0, z=2.0), lost_lane()):
        cmd = c.update(lane, 0.04)
        assert cmd.wheel == 100 and "TURNING RIGHT" in cmd.note and cmd.speed > 0


def test_committed_corner_ends_when_the_line_runs_straight_ahead_again():
    c = Controller(ControlConfig(corner_commit=True, corner_hold_min=0.1, corner_exit_frames=3))
    c.update(bend_lane(-1.0, straight=1.0), 0.04)
    notes = [c.update(lane_to(0.1), 0.1).note for _ in range(6)]
    assert "TURNING LEFT" in notes[0] and "TURNING" not in notes[-1]
    assert c.update(lane_to(0.0), 0.04).wheel == pytest.approx(STRAIGHT, abs=3)


def test_committed_corner_gives_up_after_hold_max():
    c = Controller(ControlConfig(corner_commit=True, corner_hold_max=1.0))
    c.update(bend_lane(1.0, straight=1.0), 0.04)
    notes = [c.update(lost_lane(), 0.1).note for _ in range(15)]
    assert "TURNING" in notes[0] and not any("TURNING" in n for n in notes[-4:])


def test_corner_commit_can_be_switched_off():
    c = Controller(ControlConfig(corner_commit=False))
    c.update(bend_lane(1.0, straight=1.0), 0.04)
    assert "TURNING" not in c.update(lane_to(0.0), 0.04).note


def test_sustained_sharp_steering_goes_to_full_lock_and_commits():
    """Car 2026-12-15: in hairpins the line alone gave ~85 % for seconds; by hand it was full lock."""
    c = Controller(ControlConfig(sharp_from=30.0, sharp_frames=4, sharp_heading_deg=0))
    wheels = [c.update(lane_to(3.5, z=3.0), 0.04).wheel for _ in range(5)]  # ~84 % alone
    assert 75 < wheels[0] < 100 and wheels[-1] == 100
    cmd = c.update(lost_lane(), 0.04)
    assert cmd.wheel == 100 and "TURNING RIGHT" in cmd.note  # committed: keeps turning without a line


def test_one_sharp_frame_is_not_enough():
    c = Controller(ControlConfig(sharp_from=30.0, sharp_frames=4))
    c.update(lane_to(3.5, z=3.0), 0.04)
    assert c.update(lane_to(0.0), 0.04).wheel == pytest.approx(STRAIGHT, abs=3)


def hairpin_lane(side=1.0, straight=4.0, radius=1.0, x0=-1.0):
    """The line starts x0 h to the side, runs straight for `straight` h, then a 180 deg U-turn to `side`."""
    pts = [(x0, z) for z in np.arange(2.0, 2.0 + straight, 0.5)]
    z_end = pts[-1][1]
    for a in np.linspace(0.2, math.pi, 10):
        pts.append((x0 + side * radius * (1 - math.cos(a)), z_end + radius * math.sin(a)))
    return LaneResult(path=[], path_ground=pts, mode=DASHED, confidence=1, surface="board",
                      origin=(240, 270), frame_size=(480, 270), roi_top_y=150, camera=(240, 135, 288))


def test_no_steering_to_the_outside_before_a_hairpin():
    """Car 2026-12-21: following the dashed line 1.3 h to the left pushed it out before a right hairpin."""
    far = Controller(ControlConfig()).update(hairpin_lane(1.0, straight=6.0, x0=-1.3), 0.04)
    assert "HAIRPIN RIGHT" in far.note and far.wheel >= 50.0
    assert Controller(ControlConfig(hairpin_deg=0)).update(hairpin_lane(1.0, straight=6.0, x0=-1.3), 0.04).wheel < 50


def test_hairpin_full_lock_is_committed_until_part_of_it_is_turned():
    c = Controller(ControlConfig())
    assert c.update(hairpin_lane(1.0, straight=1.0, x0=0.0), 0.04).wheel == 100
    straight_ahead = lane_to(0.0)  # the first stretch of the U looks straight: must not end the turn yet
    for _ in range(10):
        assert c.update(straight_ahead, 0.04, turned=1.0).wheel == 100
    for _ in range(80):  # 80 more deg: now more than half of the ~180 deg bend is turned
        c.update(lost_lane(), 0.04, turned=1.0)
    notes = [c.update(straight_ahead, 0.04, turned=0.0).note for _ in range(4)]
    assert "TURNING" not in notes[-1]


# ---- planned hairpin manoeuvre ([control] plan_hairpins) ----------------------------------------------

def u_lane(dist=5.0, mode=DASHED):
    """Straight for `dist` h, then a right bend of ~90 deg (only part of a U is visible, as on the car)."""
    pts = [(0.0, z) for z in np.arange(2.0, dist + 0.01, 0.5)]
    for a in np.radians(np.arange(15, 91, 15)):
        pts.append((2.0 - 2.0 * math.cos(a), dist + 2.0 * math.sin(a)))
    return LaneResult(path=[], path_ground=pts, mode=mode, confidence=1, surface="board",
                      origin=(240, 270), frame_size=(480, 270), roi_top_y=150, camera=(240, 135, 288))


def test_hairpin_plan_is_off_by_default():
    c = Controller(ControlConfig())
    notes = [c.update(u_lane(), 0.04).note for _ in range(8)]
    assert not any("PLAN" in n for n in notes)


def test_hairpin_plan_latches_after_a_vote_and_approaches_on_the_outside():
    c = Controller(ControlConfig(plan_hairpins=True))
    cmds = [c.update(u_lane(), 0.04) for _ in range(5)]
    assert "PLAN" not in cmds[0].note  # one frame is not enough (no flicker)
    assert "PLAN U RIGHT" in cmds[-1].note
    assert cmds[-1].wheel < STRAIGHT  # right bend ahead -> first move out to the left


def test_hairpin_plan_counts_down_and_turns_in_at_full_lock_even_without_a_line():
    c = Controller(ControlConfig(plan_hairpins=True, plan_turn_in=1.0))
    for _ in range(5):
        c.update(u_lane(dist=3.0), 0.04)
    cmds = [c.update(lost_lane(), 0.1) for _ in range(40)]  # line gone: the plan still knows the bend
    first = next(i for i, cmd in enumerate(cmds) if cmd.wheel == 100)
    assert "TURN IN" in cmds[first].note
    assert all("PLANNED U RIGHT" in cmd.note and cmd.wheel == 100 for cmd in cmds[first + 1:first + 5])


def test_planned_turn_is_not_released_by_the_edge_fallback_only_by_real_dashes():
    c = Controller(ControlConfig(plan_hairpins=True, plan_min_turn=10.0, corner_exit_frames=2, plan_turn_in=4.0))
    for _ in range(30):  # latch, approach, turn in (bend seen ~82 deg, well above plan_detect_deg on any machine)
        if "TURN IN" in c.update(u_lane(dist=3.0), 0.04).note:
            break
    assert c._turn is not None
    for _ in range(10):  # turned enough, the line ahead looks straight but it is the edge fallback
        cmd = c.update(lane_to(0.0, mode="edges"), 0.04, turned=5.0)
    assert cmd.wheel == 100 and "PLANNED U" in cmd.note
    notes = [c.update(lane_to(0.0), 0.04, turned=1.0).note for _ in range(4)]  # real dashes straight ahead
    assert "PLANNED U" not in notes[-1]


def test_hairpin_plan_is_dropped_when_the_bend_goes_the_other_way():
    c = Controller(ControlConfig(plan_hairpins=True))
    for _ in range(5):
        c.update(u_lane(dist=8.0), 0.04)
    left = u_lane(dist=8.0)
    left.path_ground = [(-x, z) for x, z in left.path_ground]
    notes = [c.update(left, 0.04).note for _ in range(8)]
    assert "PLAN U RIGHT" not in notes[-1]


def test_hairpin_plan_is_cancelled_at_turn_in_when_the_line_ahead_runs_the_other_way():
    # car 2026-12-23: it turned in right while the line just ahead pointed 70 deg left
    c = Controller(ControlConfig(plan_hairpins=True, plan_turn_in=2.0))
    for _ in range(5):
        c.update(u_lane(dist=3.0), 0.04)
    assert c._plan is not None
    left = lane_to(-5.0, z=2.0)  # line just ahead points ~70 deg left
    for _ in range(20):
        cmd = c.update(left, 0.1)
    assert "PLANNED U RIGHT" not in cmd.note and cmd.wheel < 50


def test_the_plan_replaces_the_old_hairpin_rule():
    # car 2026-12-23: the old rule saw a "180 deg hairpin" in a 90 deg corner and held full lock for 24 s
    assert "HAIRPIN" in Controller(ControlConfig()).update(hairpin_lane(), 0.04).note
    assert "HAIRPIN" not in Controller(ControlConfig(plan_hairpins=True)).update(hairpin_lane(), 0.04).note
