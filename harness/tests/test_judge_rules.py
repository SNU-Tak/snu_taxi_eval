"""Artificial traces for every label and for same-tick priority conflicts.

The trace is a straight drive along +x. The judge line is at x = 100 and the
segment is 100 m long, so T_max = 36 s. Frame k is at sim_t = k * 0.05.
"""

import math

import pytest

import judge_rules as R

DT = 0.05
SEGMENT = R.Segment(length_m=100.0, end_line=R.Line(100.0, 0.0, 0.0),
                    allowed_roads=frozenset({13, 3}))


def tick(frame, x=0.0, throttle=0.5, y=0.0, **kw):
    kw.setdefault("road_id", 13)
    kw.setdefault("exit_lateral_m", 0.2)
    return R.TickObs(frame=frame, sim_t=frame * DT, x=x, y=y, throttle=throttle, **kw)


def started():
    """A judge whose t0 is frame 0 (sim_t 0), ego at x = 0."""
    judge = R.Judge(SEGMENT)
    assert judge.step(tick(0)) is None
    assert judge.t0 == 0.0
    return judge


def run(judge, ticks):
    verdict = None
    for obs in ticks:
        verdict = judge.step(obs)
        if verdict is not None:
            break
    return verdict


def drive(speed, first_frame=1, n=2000, **kw):
    return [tick(k, x=speed * k * DT, **kw) for k in range(first_frame, first_frame + n)]


# ── each label ────────────────────────────────────────────────────────────────

def test_success_at_the_judge_line():
    verdict = run(started(), drive(10.0))
    assert verdict.label == R.SUCCESS
    assert verdict.frame == 200 and verdict.sim_t == pytest.approx(10.0)


def test_timeout_when_too_slow():
    verdict = run(started(), drive(1.0))
    assert verdict.label == R.TIMEOUT
    assert verdict.sim_t == pytest.approx(36.0, abs=DT)


@pytest.mark.parametrize("type_id, label", [
    ("vehicle.tesla.model3", R.COLLISION_VEHICLE),
    ("vehicle.snu.bus_5511", R.COLLISION_VEHICLE),   # parked cars and buses are vehicles
    ("walker.pedestrian.0001", R.COLLISION_PEDESTRIAN),
    ("static.prop.streetbarrier", R.COLLISION_STATIC),
    ("traffic.traffic_light", R.COLLISION_STATIC),
])
def test_collision_after_t0(type_id, label):
    judge = started()
    assert judge.step(tick(1, x=0.5)) is None
    assert judge.step(tick(2, x=1.0, collisions=(type_id,))).label == label


def test_offroad_needs_0_1_s():
    off = (True, True, False, True)
    judge = started()
    assert judge.step(tick(1, corners_on_driving=off)) is None
    assert judge.step(tick(2)) is None                      # back on the lane: streak resets
    assert judge.step(tick(3, corners_on_driving=off)) is None
    verdict = judge.step(tick(4, corners_on_driving=off))
    assert verdict.label == R.OFFROAD and verdict.frame == 4


def test_route_needs_1_s_on_a_wrong_road():
    judge = started()
    for k in range(1, 20):
        assert judge.step(tick(k, road_id=8)) is None        # 0.95 s: not yet
    assert judge.step(tick(20, road_id=8, is_junction=True)) is None  # junction resets
    for k in range(21, 40):
        assert judge.step(tick(k, road_id=8)) is None
    verdict = judge.step(tick(40, road_id=8))
    assert verdict.label == R.ROUTE and verdict.frame == 40


def test_durations_are_sim_time_when_frames_are_missing():
    # ROUTE: wrong road on frames 1-10 and 16-20, frames 11-15 never seen.
    # 15 observed ticks, but 1.0 s of sim time at frame 20.
    judge = started()
    seen = list(range(1, 11)) + list(range(16, 20))
    for k in seen:
        assert judge.step(tick(k, road_id=8)) is None        # frame 19: 0.95 s
    verdict = judge.step(tick(20, road_id=8))
    assert verdict.label == R.ROUTE and judge.frames_missing == 5

    # OFFROAD: one off-lane sample right after a gap is 0.05 s, not the gap length.
    off = (True, True, False, True)
    judge = started()
    assert judge.step(tick(1)) is None
    assert judge.step(tick(4, corners_on_driving=off)) is None   # frames 2, 3 missing
    assert judge.step(tick(5)) is None
    # Off-lane on both sides of a missing frame: 0.15 s.
    assert judge.step(tick(6, corners_on_driving=off)) is None
    assert judge.step(tick(8, corners_on_driving=off)).label == R.OFFROAD


def test_route_ignores_allowed_roads_junctions_and_no_waypoint():
    judge = started()
    for k in range(1, 60):
        road = (13, 3, None)[k % 3]
        assert judge.step(tick(k, road_id=road)) is None
    for k in range(60, 120):
        assert judge.step(tick(k, road_id=99, is_junction=True)) is None


def test_route_when_the_line_is_crossed_outside_the_exit_lane():
    assert run(started(), drive(10.0, exit_lateral_m=1.76)).label == R.ROUTE
    assert run(started(), drive(10.0, exit_lateral_m=None)).label == R.ROUTE
    assert run(started(), drive(10.0, exit_lateral_m=1.75)).label == R.SUCCESS


def test_line_extension_is_not_a_crossing():
    # 6 m to the side of a 5 m half-width line: no label at the crossing, then TIMEOUT.
    judge = started()
    assert judge.step(tick(1, x=99.5, y=6.0)) is None
    assert judge.step(tick(2, x=100.5, y=6.0, exit_lateral_m=6.0)) is None
    verdict = run(judge, [tick(k, x=100.5, y=6.0) for k in range(3, 800)])
    assert verdict.label == R.TIMEOUT


def test_inside_the_line_but_outside_the_exit_lane_is_route():
    judge = started()
    assert judge.step(tick(1, x=99.5, y=3.0)) is None
    verdict = judge.step(tick(2, x=100.5, y=3.0, exit_lateral_m=3.0))
    assert verdict.label == R.ROUTE


def test_line_half_width_comes_from_the_scenario():
    narrow = R.Segment(100.0, R.Line(100.0, 0.0, 0.0, half_width_m=2.0), frozenset({13}))
    judge = R.Judge(narrow)
    judge.step(tick(0))
    assert judge.step(tick(1, x=99.5, y=3.0)) is None
    assert judge.step(tick(2, x=100.5, y=3.0, exit_lateral_m=3.0)) is None
    assert R.Line(0.0, 0.0, 90.0).crossed(4.9, -1.0, 4.9, 1.0)      # heading north
    assert not R.Line(0.0, 0.0, 90.0).crossed(5.1, -1.0, 5.1, 1.0)
    assert not R.Line(0.0, 0.0, 90.0).crossed(0.0, 1.0, 0.0, -1.0)  # against travel


def test_sim_error_collision_before_t0():
    judge = R.Judge(SEGMENT)
    assert judge.step(tick(0, throttle=0.0)) is None
    verdict = judge.step(tick(1, throttle=0.0, collisions=("vehicle.audi.a2",)))
    assert verdict.label == R.SIM_ERROR and verdict.pre_t0


def test_collision_on_the_t0_tick_is_a_collision():
    judge = R.Judge(SEGMENT)
    assert judge.step(tick(0, throttle=0.0)) is None
    verdict = judge.step(tick(1, throttle=0.3, collisions=("vehicle.audi.a2",)))
    assert verdict.label == R.COLLISION_VEHICLE and not verdict.pre_t0


def test_sim_error_no_t0_within_30_s():
    judge = R.Judge(SEGMENT)
    for k in range(0, 601):                                  # up to exactly 30.0 s
        assert judge.step(tick(k, throttle=0.0)) is None
    assert judge.step(tick(601, throttle=0.0)).label == R.SIM_ERROR
    assert judge.t0 is None


def test_sim_error_more_than_ten_missing_frames():
    judge = started()
    assert judge.step(tick(6)) is None                       # 5 missing
    assert judge.step(tick(12)) is None                      # 10 missing in total
    assert judge.frames_missing == 10
    verdict = judge.step(tick(14))                           # 11
    assert verdict.label == R.SIM_ERROR and judge.frames_missing == 11


def test_sim_error_reported_by_the_harness_or_frame_going_back():
    assert started().step(tick(1, sim_failure="CARLA connection lost")).label == R.SIM_ERROR
    judge = started()
    judge.step(tick(5))
    assert judge.step(tick(3)).label == R.SIM_ERROR


def test_stack_fail_node_exit_or_non_finite_control():
    verdict = started().step(tick(1, stack_failure="rl_planner exited (-11)"))
    assert verdict.label == R.STACK_FAIL and not verdict.pre_t0
    assert started().step(tick(1, steer=math.nan)).label == R.STACK_FAIL
    assert started().step(tick(1, throttle=math.inf)).label == R.STACK_FAIL


def test_stack_fail_before_t0_is_flagged_not_sim_error():
    judge = R.Judge(SEGMENT)
    assert judge.step(tick(0, throttle=0.0)) is None
    verdict = judge.step(tick(1, throttle=0.0, stack_failure="rl_planner exited (1)"))
    assert verdict.label == R.STACK_FAIL and verdict.pre_t0


# ── t0 and episode clock ──────────────────────────────────────────────────────

def test_t0_is_the_first_tick_with_throttle():
    judge = R.Judge(SEGMENT)
    for k in range(0, 100):
        assert judge.step(tick(k, throttle=0.0, brake=1.0)) is None
    assert judge.t0 is None
    judge.step(tick(100, throttle=0.01))
    assert judge.t0 == pytest.approx(5.0) and judge.t0_frame == 100
    # T_max counts from t0, not from the first observed tick.
    verdict = run(judge, [tick(k, x=0.0) for k in range(101, 2000)])
    assert verdict.label == R.TIMEOUT
    assert verdict.sim_t - judge.t0 == pytest.approx(36.0, abs=DT)


def test_driving_rules_do_not_run_before_t0():
    judge = R.Judge(SEGMENT)
    off = (False, False, False, False)
    for k in range(0, 100):
        assert judge.step(tick(k, throttle=0.0, road_id=99, corners_on_driving=off)) is None


def test_first_verdict_is_final_and_repeated_frames_are_ignored():
    judge = started()
    assert judge.step(tick(0)) is None                       # frame 0 again
    assert judge.frames_missing == 0
    first = judge.step(tick(1, collisions=("vehicle.audi.a2",)))
    again = judge.step(tick(2, x=200.0))                     # would be a line crossing
    assert first.label == R.COLLISION_VEHICLE and again is first


# ── same-tick conflicts follow judge_rules.PRIORITY ────────────────────────────

CROSS = dict(x=100.5)                                        # previous tick was at x < 100
OFF = dict(corners_on_driving=(False, True, True, True))


def judge_before_line(offroad_streak=False):
    judge = started()
    extra = OFF if offroad_streak else {}
    assert judge.step(tick(1, x=99.5, **extra)) is None
    return judge


@pytest.mark.parametrize("obs_kw, expected", [
    # collision and success on the same tick
    (dict(collisions=("vehicle.audi.a2",), **CROSS), R.COLLISION_VEHICLE),
    (dict(collisions=("static.prop.bin",), **CROSS), R.COLLISION_STATIC),
    # SIM_ERROR beats everything
    (dict(sim_failure="bridge died", stack_failure="planner exited",
          collisions=("vehicle.audi.a2",), **CROSS), R.SIM_ERROR),
    # STACK_FAIL beats collision and success
    (dict(stack_failure="planner exited", collisions=("vehicle.audi.a2",), **CROSS),
     R.STACK_FAIL),
    (dict(steer=math.nan, **CROSS), R.STACK_FAIL),
    # two contacts on one tick
    (dict(collisions=("static.prop.bin", "vehicle.audi.a2")), R.COLLISION_VEHICLE),
    (dict(collisions=("vehicle.audi.a2", "walker.pedestrian.0001")), R.COLLISION_PEDESTRIAN),
])
def test_priority_on_the_same_tick(obs_kw, expected):
    assert judge_before_line().step(tick(2, **{"x": 99.8, **obs_kw})).label == expected


def test_offroad_beats_success_and_route():
    judge = judge_before_line(offroad_streak=True)
    assert judge.step(tick(2, **CROSS, **OFF)).label == R.OFFROAD
    judge = judge_before_line(offroad_streak=True)
    assert judge.step(tick(2, **CROSS, **OFF, exit_lateral_m=3.0)).label == R.OFFROAD


def test_collision_beats_offroad():
    judge = judge_before_line(offroad_streak=True)
    verdict = judge.step(tick(2, x=99.8, collisions=("static.prop.bin",), **OFF))
    assert verdict.label == R.COLLISION_STATIC


def just_before_t_max():
    """A judge at frame 719 (35.95 s after t0), ego still 0.5 m before the line."""
    judge = started()
    for k in range(1, 720):
        assert judge.step(tick(k, x=99.5)) is None
    return judge


def at_t_max(**kw):
    """Tick exactly at t - t0 == T_max (36 s), crossing the line on that tick."""
    return just_before_t_max().step(R.TickObs(
        frame=720, sim_t=36.0, x=100.5, y=0.0, throttle=0.5, road_id=13, **kw))


def test_success_beats_timeout_at_exactly_t_max():
    assert at_t_max(exit_lateral_m=0.0).label == R.SUCCESS


def test_wrong_exit_lane_beats_timeout():
    assert at_t_max(exit_lateral_m=2.5).label == R.ROUTE


def test_crossing_after_t_max_is_timeout():
    judge = just_before_t_max()
    verdict = judge.step(R.TickObs(frame=721, sim_t=36.05, x=100.5, y=0.0, throttle=0.5,
                                   road_id=13, exit_lateral_m=0.0))
    assert verdict.label == R.TIMEOUT and judge.frames_missing == 1


# ── helpers ───────────────────────────────────────────────────────────────────

def test_every_label_has_a_priority_and_is_covered():
    assert set(R.LABELS) == {
        R.SIM_ERROR, R.STACK_FAIL, R.COLLISION_VEHICLE, R.COLLISION_PEDESTRIAN,
        R.COLLISION_STATIC, R.OFFROAD, R.ROUTE, R.SUCCESS, R.TIMEOUT, R.STALL, R.TIMEOUT_CAP}
    order = [R.PRIORITY[label][0] for label in (
        R.SIM_ERROR, R.STACK_FAIL, R.COLLISION_VEHICLE, R.OFFROAD, R.ROUTE, R.SUCCESS,
        R.TIMEOUT)]
    assert order == [1, 2, 3, 4, 5, 6, 7]


def test_signed_distance_follows_the_travel_direction():
    north = R.Line(10.0, 20.0, 90.0)
    assert north.signed_distance(10.0, 15.0) == pytest.approx(-5.0)
    assert north.signed_distance(40.0, 23.0) == pytest.approx(3.0)   # lateral offset ignored
    assert R.t_max_s(130.0) == pytest.approx(46.8)


# ── recorded quantities ───────────────────────────────────────────────────────

def test_polyline_and_box_distances():
    lane = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)]
    assert R.polyline_distance(5.0, 1.2, lane) == pytest.approx(1.2)
    assert R.polyline_distance(12.0, 12.0, lane) == pytest.approx(math.hypot(2.0, 2.0))
    assert R.polyline_distance(1.0, 1.0, []) is None
    ego = R.box_corners(0.0, 0.0, 0.0, 2.0, 1.0)
    ahead = R.box_corners(7.0, 0.0, 0.0, 2.0, 1.0)
    assert R.box_gap(ego, ahead) == pytest.approx(3.0)
    turned = R.box_corners(0.0, 4.0, math.pi / 2, 2.0, 1.0)     # nose to side, 1 m apart
    assert R.box_gap(ego, turned) == pytest.approx(1.0)
    assert R.box_gap(ego, R.box_corners(1.0, 0.5, 0.3, 2.0, 1.0)) == 0.0


def test_ttc_constant_velocity():
    assert R.ttc_constant_velocity(10.0, 14.0, 0.0, -5.0, 0.0) == pytest.approx(2.0)
    assert R.ttc_constant_velocity(10.0, 14.0, 0.0, 5.0, 0.0) is None     # opening
    assert R.ttc_constant_velocity(10.0, 14.0, 0.0, 0.0, 3.0) is None     # passing sideways


def trace_row(k, v, a_long=0.0, brake=0.0, a_lat=0.0, **kw):
    row = dict(frame=k, sim_t=k * DT, x=0.0, y=0.0, yaw=0.0, v=v, a_long=a_long, a_lat=a_lat,
               throttle=0.0, brake=brake, steer=0.0, road_id=13, lane_id=-1, is_junction=False,
               lat_offset_route=0.0, in_opposite_lane=False, speed_over_limit=v > 30 / 3.6,
               nearest_actor_id="", nearest_dist="", min_ttc_cv="")
    row.update(kw)
    return row


def test_summary_counts_from_t0_and_measures_comfort_in_sim_time():
    rows = [trace_row(k, v=5.0, x=0.25 * k) for k in range(0, 200)]
    for k in range(100, 120):                       # 1.0 s at 9 m/s, 1.0 s of 2.5 m/s^2 lateral
        rows[k].update(v=9.0, speed_over_limit=True, a_lat=2.5, in_opposite_lane=True,
                       nearest_dist=4.0 - 0.1 * (k - 100), min_ttc_cv=3.0)
    out = R.summarize(rows, t0=2.0)                 # frames 0-39 are before t0
    assert out["progress_m"] == pytest.approx(0.25 * 159)
    assert out["max_speed_mps"] == 9.0
    assert out["time_over_limit_s"] == pytest.approx(1.0)
    assert out["opposite_lane_time_s"] == pytest.approx(1.0)
    # the 0.25 s average lags the step by a few samples on the way up and on the way down
    assert out["time_over_comfort_lat_s"] == pytest.approx(0.9, abs=0.15)
    assert out["max_abs_a_lat"] == pytest.approx(2.5)
    assert out["min_dist_actor"] == pytest.approx(2.1) and out["min_ttc"] == 3.0
    assert out["hard_brake_events"] == 0 and out["hard_brake_with_projection"] == ""
    assert R.summarize(rows, t0=None)["progress_m"] == 0.0


def test_hard_brake_events():
    def rows_with(spans, full=()):
        rows = [trace_row(k, v=6.0) for k in range(0, 400)]
        for a, b in spans:
            for k in range(a, b):
                rows[k]["a_long"] = -4.0
        for k in full:
            rows[k]["brake"] = 1.0
        return rows

    # 0.5 s beyond 3.0 m/s^2 -> one event; 0.1 s is too short
    assert R.summarize(rows_with([(100, 110)]), 0.0)["hard_brake_events"] == 1
    assert R.summarize(rows_with([(100, 103)]), 0.0)["hard_brake_events"] == 0
    assert R.summarize(rows_with([(100, 110), (200, 215)]), 0.0)["hard_brake_events"] == 2
    # a full brake while moving counts even for one tick; at standstill it does not
    assert R.summarize(rows_with([], full=[150]), 0.0)["hard_brake_events"] == 1
    standing = [trace_row(k, v=0.0, brake=1.0) for k in range(0, 100)]
    assert R.summarize(standing, 0.0)["hard_brake_events"] == 0
    out = R.summarize(rows_with([(100, 140)]), 0.0)
    assert out["time_over_comfort_brake_s"] == pytest.approx(2.0, abs=0.3)
    assert out["time_over_comfort_jerk_s"] > 0.0 and out["max_jerk"] > 2.5


def test_t_max_extra_adds_to_the_length_rule():
    seg = R.Segment(100.0, R.Line(100.0, 0.0, 0.0), frozenset({13}), t_max_extra_s=22.5)
    judge = R.Judge(seg)
    assert judge.t_max_s == pytest.approx(36.0 + 22.5)
    verdict = run(judge, (tick(k, x=50.0) for k in range(int(70.0 / DT))))
    # not at the plain 36 s: TIMEOUT at 58.5 s
    assert verdict.label == R.TIMEOUT
    assert verdict.sim_t == pytest.approx(58.5, abs=DT)


# ── general mode (G set, user 2026-11-18) ──────────────────────────────────────

GENERAL = R.Segment(length_m=100.0, end_line=R.Line(100.0, 0.0, 0.0),
                    allowed_roads=frozenset({13}), general=True)


def run_general(ticks):
    judge = R.Judge(GENERAL)
    verdict = None
    for t in ticks:
        verdict = judge.step(t)
        if verdict is not None:
            break
    return judge, verdict


def test_general_late_arrival_is_success_marked_late():
    # T_max = 36 s; cross at 50 s
    ticks = [tick(f, x=min(99.0, f * 0.099), road_id=13, speed=2.0) for f in range(1, 1000)]
    ticks.append(tick(1000, x=100.5, road_id=13, speed=2.0, exit_lateral_m=0.1))
    judge, verdict = run_general(ticks)
    assert verdict.label == R.SUCCESS and judge.late is True
    assert judge.t_arrive == pytest.approx(1000 * DT - DT, abs=0.06)


def test_general_stall_needs_a_clear_front_for_20_s():
    stopped_clear = [tick(f, x=10.0, road_id=13, speed=0.0, front_clear=True) for f in range(1, 500)]
    _, verdict = run_general(stopped_clear)
    assert verdict.label == R.STALL
    behind_lead = [tick(f, x=10.0, road_id=13, speed=0.0, front_clear=False) for f in range(1, 500)]
    _, verdict = run_general(behind_lead)
    assert verdict is None


def test_general_cap_is_max_of_300_s_and_3_t_max():
    judge = R.Judge(GENERAL)
    assert judge.cap_s == pytest.approx(300.0)
    long = R.Segment(1951.7, R.Line(0.0, 0.0, 0.0), frozenset({13}), general=True)
    assert R.Judge(long).cap_s == pytest.approx(3 * 0.36 * 1951.7)
    moving = [tick(f, x=10.0 + f * 1e-4, road_id=13, speed=1.0) for f in range(1, 6003)]
    _, verdict = run_general(moving)
    assert verdict.label == R.TIMEOUT_CAP


def test_general_offroad_does_not_end_the_episode_and_keeps_the_label():
    off = (False, True, True, True)
    ticks = [tick(f, x=f * 0.1, road_id=13, speed=2.0, corners_on_driving=off if 100 < f < 200 else
                  (True,) * 4) for f in range(1, 999)]
    ticks.append(tick(999, x=100.5, road_id=13, speed=2.0, exit_lateral_m=0.1))
    judge, verdict = run_general(ticks)
    assert verdict.label == R.OFFROAD and "then SUCCESS" in verdict.reason
    assert judge.t_arrive is not None and judge.offroad_s == pytest.approx(99 * DT, abs=0.06)


def test_general_left_the_road_ends_it():
    ticks = [tick(f, x=10.0 + f * 0.01, road_id=None, speed=2.0,
                  corners_on_driving=(False,) * 4) for f in range(1, 400)]
    _, verdict = run_general(ticks)
    assert verdict.label == R.OFFROAD and "left the road" in verdict.reason


def test_box_contact_for_0_1_s_is_only_flagged():
    judge = started()
    assert judge.step(tick(1, contact="walker.pedestrian.0001")) is None      # one tick: not yet
    assert judge.step(tick(2)) is None and judge.contact is None               # gone: streak resets
    assert judge.step(tick(3, contact="vehicle.tesla.model3")) is None
    assert judge.step(tick(4, contact="vehicle.tesla.model3")) is None         # flagged, no verdict
    assert judge.contact[1] == "vehicle.tesla.model3" and judge.contact_s > 0.0
