"""Episode outcome rules: PROTOCOL.md section 5, SCRIPT_GUIDELINE.md 5.2.

No CARLA and no ROS in here. The judge client turns every simulation tick into
a TickObs and feeds it to Judge.step(); the first label that fires is final.
All positions are in the map frame, the same frame the scenario files use.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

SIM_ERROR = "SIM_ERROR"
STACK_FAIL = "STACK_FAIL"
COLLISION_VEHICLE = "COLLISION_VEHICLE"
COLLISION_PEDESTRIAN = "COLLISION_PEDESTRIAN"
COLLISION_STATIC = "COLLISION_STATIC"
OFFROAD = "OFFROAD"
ROUTE = "ROUTE"
SUCCESS = "SUCCESS"
TIMEOUT = "TIMEOUT"
# General-driving set (G, user 2026-11-18): no T_max failure; these end an episode instead.
STALL = "STALL"                # stopped with a clear road ahead for stall_s
TIMEOUT_CAP = "TIMEOUT_CAP"    # still driving at max(cap_min_s, cap_factor * T_max)

# Lower wins when several labels fire on the same tick (PROTOCOL section 5).
# The protocol does not rank the three collision kinds against each other;
# the order below only makes a same-tick double contact deterministic.
PRIORITY = {
    SIM_ERROR: (1, 0),
    STACK_FAIL: (2, 0),
    COLLISION_PEDESTRIAN: (3, 0),
    COLLISION_VEHICLE: (3, 1),
    COLLISION_STATIC: (3, 2),
    OFFROAD: (4, 0),
    ROUTE: (5, 0),
    SUCCESS: (6, 0),
    TIMEOUT: (7, 0),
    STALL: (7, 1),
    TIMEOUT_CAP: (7, 2),
}
LABELS = tuple(PRIORITY)


@dataclass(frozen=True)
class Limits:
    max_missing_frames: int = 10      # more than this in one episode -> SIM_ERROR
    t0_deadline_s: float = 30.0       # sim time from the first observed tick
    offroad_s: float = 0.1            # sim time with a corner off Driving lanes (2 ticks)
    # box contact (user 2026-12-01): the ego collision sensor missed a walker running into the ego
    # (P06 dash) and an oncoming car hitting it (Bpower Bonc -3) in the 12-01 full run, but a box gap
    # of 0 is not always a hit (G4 D1 0.5: a Tesla box includes its mirrors, no contact in the video).
    # So a gap <= contact_gap_m for contact_s only FLAGS the episode (Judge.contact, the notes);
    # the label stays, and flagged episodes are checked in the video before the statistics. One tick
    # is not flagged: a just-spawned actor showed a single 0.0 gap twice (JP74).
    contact_gap_m: float = 0.01
    contact_s: float = 0.1
    route_s: float = 1.0              # sim time on a road outside allowed_roads
    exit_lateral_tol_m: float = 1.75  # to the expected exit lane centre, at the judge line
    t_max_s_per_m: float = 0.36
    # general mode (Segment.general): STALL = speed < stall_speed_mps for stall_s with the road ahead
    # clear (TickObs.front_clear); TIMEOUT_CAP at max(cap_min_s, cap_factor * T_max)
    stall_speed_mps: float = 0.1
    stall_s: float = 20.0
    cap_min_s: float = 300.0
    cap_factor: float = 3.0
    # general mode: OFFROAD / ROUTE do not end the episode (user 2026-11-18 17:05); it ends when the
    # ego has no Driving lane under its centre for lost_s ("left the road")
    lost_s: float = 10.0


@dataclass(frozen=True)
class Line:
    """Judge line: a segment centred on (x, y), perpendicular to the travel direction.

    (x, y) sits on the centre of the expected exit lane. A crossing further than
    half_width_m from it is ignored, so the ego passing the line's extension
    somewhere else on the map does not count.
    """

    x: float
    y: float
    yaw_deg: float
    half_width_m: float = 5.0

    def signed_distance(self, x: float, y: float) -> float:
        """Distance along the travel direction: negative before the line, positive past it."""
        yaw = math.radians(self.yaw_deg)
        return (x - self.x) * math.cos(yaw) + (y - self.y) * math.sin(yaw)

    def lateral_offset(self, x: float, y: float) -> float:
        """Distance along the line from its centre, positive to the left of travel."""
        yaw = math.radians(self.yaw_deg)
        return -(x - self.x) * math.sin(yaw) + (y - self.y) * math.cos(yaw)

    def crossed(self, x0: float, y0: float, x1: float, y1: float) -> bool:
        """Did the move (x0, y0) -> (x1, y1) pass the segment in the travel direction?"""
        d0, d1 = self.signed_distance(x0, y0), self.signed_distance(x1, y1)
        if not d0 < 0.0 <= d1:
            return False
        k = -d0 / (d1 - d0)
        lateral = self.lateral_offset(x0 + k * (x1 - x0), y0 + k * (y1 - y0))
        return abs(lateral) <= self.half_width_m


@dataclass(frozen=True)
class Segment:
    length_m: float
    end_line: Line
    allowed_roads: frozenset
    # Added to 0.36 L, e.g. the bus dwell of O_power_B/C (the YAML's segment.t_max_extra_s)
    t_max_extra_s: float = 0.0
    # General-driving judging (G set): T_max is not a failure, only a "late" mark; the episode
    # runs to SUCCESS / a failure label / STALL / TIMEOUT_CAP.
    general: bool = False


@dataclass(frozen=True)
class TickObs:
    """What the judge client saw on one simulation tick."""

    frame: int
    sim_t: float                  # snapshot.timestamp.elapsed_seconds
    x: float                      # ego centre
    y: float
    throttle: float               # ego.get_control(), the values CARLA applied
    brake: float = 0.0
    steer: float = 0.0
    # One flag per bounding-box corner: is there a Driving waypoint under it
    # (map.get_waypoint(p, project_to_road=False, lane_type=Driving) is not None), or a
    # waypoint of a lane the scenario adds (segment.extra_drivable_lanes, e.g. the O shoulder)?
    corners_on_driving: tuple = (True, True, True, True)
    road_id: Optional[int] = None  # drivable waypoint under the ego centre (as above); None if none
    is_junction: bool = False
    # Lateral distance from the ego centre to the centre of the expected exit lane.
    exit_lateral_m: Optional[float] = None
    # type_id of the other actor, one entry per collision-sensor event since the last tick.
    collisions: tuple = ()
    stack_failure: Optional[str] = None  # a stack node exited (reported by run_batch)
    sim_failure: Optional[str] = None    # CARLA / bridge / harness failure
    delta_s: float = 0.05                # snapshot.timestamp.delta_seconds
    speed: float = 0.0                   # ego speed [m/s] (general mode STALL)
    # general mode: True unless a moving vehicle (> 0.5 m/s) is ahead of the ego within 15 m
    # with a gap that is not growing (waiting behind a lead / yielding is not a stall)
    front_clear: bool = True
    # type_id of the nearest vehicle / walker when its bounding box touches the ego's
    # (gap <= Limits.contact_gap_m), else None
    contact: Optional[str] = None


@dataclass(frozen=True)
class Verdict:
    label: str
    frame: int
    sim_t: float
    reason: str
    pre_t0: bool  # fired before the first throttle (only SIM_ERROR and STACK_FAIL can)


def t_max_s(length_m: float, limits: Limits = Limits()) -> float:
    return limits.t_max_s_per_m * length_m


def classify_collision(other_type_id: str) -> str:
    if other_type_id.startswith("vehicle."):
        return COLLISION_VEHICLE
    if other_type_id.startswith("walker."):
        return COLLISION_PEDESTRIAN
    return COLLISION_STATIC


def first_by_priority(candidates):
    """candidates: [(label, reason)] -> the one PROTOCOL section 5 ranks first, or None."""
    return min(candidates, key=lambda c: PRIORITY[c[0]], default=None)


class HeldFor:
    """Sim time a condition has held without a break.

    Each sample stands for the simulation step that ended at it, so two
    consecutive 0.05 s ticks give 0.1 s. A tick the judge missed between two
    samples that both hold counts as held.
    """

    EPS = 1e-6  # timestamps are sums of 0.05; 0.1 can come out as 0.0999999

    def __init__(self):
        self._since: Optional[float] = None

    def update(self, holds: bool, sim_t: float, delta_s: float) -> float:
        if not holds:
            self._since = None
            return 0.0
        if self._since is None:
            self._since = sim_t - delta_s
        return sim_t - self._since

    def reached(self, holds: bool, sim_t: float, delta_s: float, threshold_s: float) -> bool:
        return self.update(holds, sim_t, delta_s) >= threshold_s - self.EPS


class Judge:
    """One episode. Feed ticks in order; the first verdict is kept."""

    def __init__(self, segment: Segment, limits: Limits = Limits()):
        self.segment = segment
        self.limits = limits
        self.t_max_s = t_max_s(segment.length_m, limits) + segment.t_max_extra_s
        self.verdict: Optional[Verdict] = None
        self.t0: Optional[float] = None
        self.t0_frame: Optional[int] = None
        self.frames_missing = 0
        self._first_sim_t: Optional[float] = None
        self._prev_frame: Optional[int] = None
        self._prev_xy: Optional[tuple] = None
        self._offroad = HeldFor()
        self._contact = HeldFor()
        self.contact = None                  # (elapsed s, type) of the first box contact >= contact_s
        self.contact_s = 0.0                 # sim time in box contact after that (flag only)
        self._route = HeldFor()
        self._stall = HeldFor()
        self.cap_s = max(limits.cap_min_s, limits.cap_factor * self.t_max_s)
        self.late: Optional[bool] = None     # general mode: judge line crossed after T_max
        self.t_arrive: Optional[float] = None
        self._lost = HeldFor()
        self.first_fail = None               # general mode: (label, reason, elapsed) of the first OFFROAD / ROUTE
        self.offroad_s = 0.0                 # general mode: sim time with a corner off Driving lanes
        self.end_event = ""                  # general mode: what ended the episode

    def abort(self, reason: str, frame: int, sim_t: float) -> Verdict:
        """SIM_ERROR from outside the tick stream (CARLA stopped ticking, ego gone)."""
        if self.verdict is None:
            self.verdict = Verdict(SIM_ERROR, frame, sim_t, reason, pre_t0=self.t0 is None)
        return self.verdict

    def step(self, obs: TickObs) -> Optional[Verdict]:
        if self.verdict is not None:
            return self.verdict
        if self._prev_frame is not None and obs.frame == self._prev_frame:
            return None  # the same tick delivered twice

        found = []

        if self._prev_frame is None:
            self._first_sim_t = obs.sim_t
        elif obs.frame < self._prev_frame:
            found.append((SIM_ERROR, f"frame went back {self._prev_frame} -> {obs.frame}"))
        else:
            self.frames_missing += obs.frame - self._prev_frame - 1
        self._prev_frame = obs.frame

        if self.frames_missing > self.limits.max_missing_frames:
            found.append((SIM_ERROR, f"{self.frames_missing} frames missing"))
        if obs.sim_failure:
            found.append((SIM_ERROR, obs.sim_failure))
        if obs.stack_failure:
            found.append((STACK_FAIL, obs.stack_failure))

        control_ok = all(math.isfinite(v) for v in (obs.throttle, obs.brake, obs.steer))
        if not control_ok:
            found.append((STACK_FAIL, "non-finite control applied "
                          f"(throttle {obs.throttle}, brake {obs.brake}, steer {obs.steer})"))

        if self.t0 is None and control_ok and obs.throttle > 0.0:
            self.t0, self.t0_frame = obs.sim_t, obs.frame

        if self.t0 is None:
            if obs.collisions:
                found.append((SIM_ERROR, f"collision before t0 with {obs.collisions[0]}"))
            if obs.sim_t - self._first_sim_t > self.limits.t0_deadline_s:
                found.append((SIM_ERROR,
                              f"no throttle within {self.limits.t0_deadline_s:g} s of sim time"))
        else:
            elapsed = obs.sim_t - self.t0

            for other in obs.collisions:
                found.append((classify_collision(other), f"collision with {other}"))
            if self._contact.reached(obs.contact is not None, obs.sim_t, obs.delta_s,
                                     self.limits.contact_s) and not obs.collisions:
                if self.contact is None:
                    self.contact = (round(elapsed, 2), obs.contact)
                self.contact_s += obs.delta_s

            off = sum(1 for on_lane in obs.corners_on_driving if not on_lane)
            general = self.segment.general
            if general and off > 0:
                self.offroad_s += obs.delta_s
            if self._offroad.reached(off > 0, obs.sim_t, obs.delta_s, self.limits.offroad_s):
                if general:
                    if self.first_fail is None:
                        self.first_fail = (OFFROAD, f"{off} corner(s) off Driving lanes at {elapsed:.1f} s",
                                           elapsed)
                else:
                    found.append((OFFROAD, f"{off} corner(s) off Driving lanes for "
                                  f">= {self.limits.offroad_s:g} s"))

            # No Driving waypoint under the centre is OFFROAD's business, not ROUTE's.
            wrong_road = (obs.road_id is not None and not obs.is_junction
                          and obs.road_id not in self.segment.allowed_roads)
            if self._route.reached(wrong_road, obs.sim_t, obs.delta_s, self.limits.route_s):
                if self.segment.general:
                    if self.first_fail is None:
                        self.first_fail = (ROUTE, f"on road {obs.road_id} at {elapsed:.1f} s", elapsed)
                else:
                    found.append((ROUTE, f"on road {obs.road_id} for >= {self.limits.route_s:g} s"))

            if self._prev_xy is not None and self.segment.end_line.crossed(
                    *self._prev_xy, obs.x, obs.y):
                lateral = obs.exit_lateral_m
                if lateral is None or lateral > self.limits.exit_lateral_tol_m:
                    shown = "unknown" if lateral is None else f"{lateral:.2f} m"
                    found.append((ROUTE, "crossed the judge line outside the expected exit "
                                  f"lane (lateral {shown})"))
                    if self.segment.general:
                        self.t_arrive, self.late = elapsed, elapsed > self.t_max_s
                elif self.segment.general:
                    self.t_arrive, self.late = elapsed, elapsed > self.t_max_s
                    found.append((SUCCESS, f"judge line crossed at {elapsed:.2f} s"
                                  f"{' (late, T_max %.1f s)' % self.t_max_s if self.late else ''}, "
                                  f"lateral {lateral:.2f} m"))
                elif elapsed <= self.t_max_s:
                    found.append((SUCCESS, f"judge line crossed at {elapsed:.2f} s, "
                                  f"lateral {lateral:.2f} m"))

            if self.segment.general:
                if self._lost.reached(obs.road_id is None, obs.sim_t, obs.delta_s, self.limits.lost_s):
                    found.append((OFFROAD, f"left the road: no Driving lane under the centre for "
                                  f"{self.limits.lost_s:g} s at {elapsed:.1f} s"))
                stalled = obs.speed < self.limits.stall_speed_mps and obs.front_clear
                if self._stall.reached(stalled, obs.sim_t, obs.delta_s, self.limits.stall_s):
                    found.append((STALL, f"stopped (< {self.limits.stall_speed_mps:g} m/s) with a "
                                  f"clear road ahead for {self.limits.stall_s:g} s at {elapsed:.1f} s"))
                if elapsed >= self.cap_s:
                    found.append((TIMEOUT_CAP, f"{elapsed:.2f} s >= cap {self.cap_s:.0f} s "
                                  f"(max({self.limits.cap_min_s:g}, {self.limits.cap_factor:g} T_max))"))
            elif elapsed >= self.t_max_s:
                found.append((TIMEOUT, f"{elapsed:.2f} s >= T_max {self.t_max_s:.2f} s"))

        self._prev_xy = (obs.x, obs.y)

        first = first_by_priority(found)
        if first is not None and self.segment.general:
            # the first OFFROAD / ROUTE keeps the label; what ended the run is recorded separately
            self.end_event = f"{first[0]}: {first[1]}"
            if self.first_fail is not None and first[0] in (SUCCESS, STALL, TIMEOUT_CAP, OFFROAD, ROUTE):
                first = (self.first_fail[0], f"{self.first_fail[1]}; then {first[0]}: {first[1]}")
        if first is not None:
            self.verdict = Verdict(first[0], obs.frame, obs.sim_t, first[1],
                                   pre_t0=self.t0 is None)
        return self.verdict


# ── recorded quantities (PROTOCOL 5.1; reported, not gated) ───────────────────

@dataclass(frozen=True)
class Comfort:
    """The only place these reference values live."""

    a_long_max: float = 2.0        # [m/s^2] longitudinal acceleration
    brake_max: float = 3.0         # [m/s^2] normal braking; beyond it is a hard brake
    a_lat_max: float = 2.0         # [m/s^2]
    jerk_max: float = 2.5          # [m/s^3] longitudinal
    hard_brake_min_s: float = 0.2  # a hard brake has to last this long to count
    full_brake: float = 0.99       # applied brake at or above this is a full brake
    moving_mps: float = 0.5        # ... while faster than this (a standstill hold is not an event)
    speed_limit_mps: float = 30.0 / 3.6
    accel_window_s: float = 0.25   # CARLA accelerations are averaged over this before use


TRACE_COLUMNS = (
    "frame", "sim_t", "x", "y", "yaw", "v", "a_long", "a_lat", "throttle", "brake", "steer",
    "road_id", "lane_id", "is_junction", "lat_offset_route", "in_opposite_lane",
    "speed_over_limit", "nearest_actor_id", "nearest_type", "nearest_dist", "min_ttc_cv", "front_clear",
    "oncoming_gap", "lead_gap", "lead_ttc")


def point_segment_distance(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    n2 = dx * dx + dy * dy
    k = 0.0 if n2 == 0.0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / n2))
    return math.hypot(px - ax - k * dx, py - ay - k * dy)


def polyline_distance(x, y, points):
    """Distance from (x, y) to a polyline [(x, y), ...]; None if it has no points."""
    if not points:
        return None
    if len(points) == 1:
        return math.hypot(x - points[0][0], y - points[0][1])
    return min(point_segment_distance(x, y, *a, *b) for a, b in zip(points, points[1:]))


def box_corners(x, y, yaw, half_length, half_width):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * dx - s * dy, y + s * dx + c * dy)
            for dx, dy in ((half_length, half_width), (half_length, -half_width),
                           (-half_length, -half_width), (-half_length, half_width))]


def _inside(p, poly):
    sign = 0
    for a, b in zip(poly, poly[1:] + poly[:1]):
        cross = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
        if cross != 0.0:
            if sign and (cross > 0) != (sign > 0):
                return False
            sign = 1 if cross > 0 else -1
    return True


def box_gap(a, b):
    """Shortest distance between two convex boxes given as corner lists; 0 if they overlap."""
    if any(_inside(p, b) for p in a) or any(_inside(p, a) for p in b):
        return 0.0
    gap = math.inf
    for poly, other in ((a, b), (b, a)):
        for p in poly:
            for q0, q1 in zip(other, other[1:] + other[:1]):
                gap = min(gap, point_segment_distance(*p, *q0, *q1))
    return gap


def ttc_constant_velocity(gap, rel_x, rel_y, rel_vx, rel_vy):
    """Time until the gap closes if both keep their velocity; None if not closing.

    rel_* = other minus ego. The closing speed is taken along the line between centres.
    """
    dist = math.hypot(rel_x, rel_y)
    if dist < 1e-6:
        return 0.0
    closing = -(rel_x * rel_vx + rel_y * rel_vy) / dist
    return gap / closing if closing > 1e-3 else None


def smooth(times, values, window_s):
    """Mean over the samples in (t - window_s, t], for every t."""
    out, start, total = [], 0, 0.0
    for k, (t, value) in enumerate(zip(times, values)):
        total += value
        while times[start] <= t - window_s:
            total -= values[start]
            start += 1
        out.append(total / (k - start + 1))
    return out


def summarize(rows, t0, comfort: Comfort = Comfort()):
    """Episode metrics from trace rows (dicts keyed by TRACE_COLUMNS), counted from t0.

    Accelerations are smoothed over comfort.accel_window_s first; every "time
    over" is the sum of the step lengths of the samples over the reference.
    """
    empty = {
        "progress_m": 0.0, "min_dist_actor": "", "min_ttc": "", "time_over_limit_s": 0.0,
        "max_speed_mps": 0.0, "max_abs_a_long": 0.0, "max_abs_a_lat": 0.0, "max_jerk": 0.0,
        "opposite_lane_time_s": 0.0, "time_over_comfort_long_s": 0.0,
        "time_over_comfort_brake_s": 0.0, "time_over_comfort_lat_s": 0.0,
        "time_over_comfort_jerk_s": 0.0, "hard_brake_events": 0,
        "hard_brake_with_projection": ""}
    if t0 is None:
        return empty
    start = next((k for k, r in enumerate(rows) if r["sim_t"] >= t0), None)
    if start is None:
        return empty
    rows = rows[start:]
    times = [r["sim_t"] for r in rows]
    steps = [0.0] + [b - a for a, b in zip(times, times[1:])]
    a_long = smooth(times, [r["a_long"] for r in rows], comfort.accel_window_s)
    a_lat = smooth(times, [r["a_lat"] for r in rows], comfort.accel_window_s)
    jerk = [0.0] + [(b - a) / dt if dt > 0 else 0.0
                    for a, b, dt in zip(a_long, a_long[1:], steps[1:])]

    def time_where(flags):
        return sum(dt for dt, flag in zip(steps, flags) if flag)

    # A hard brake is a run of braking beyond the reference that lasts long
    # enough, or any run containing a full brake while moving.
    events, run_s, run_full, in_run = 0, 0.0, False, False
    for r, a, dt in zip(rows, a_long, steps):
        full = r["brake"] >= comfort.full_brake and r["v"] > comfort.moving_mps
        if a < -comfort.brake_max or full:
            run_s = run_s + dt if in_run else 0.0
            run_full, in_run = run_full or full, True
        else:
            if in_run and (run_full or run_s >= comfort.hard_brake_min_s - HeldFor.EPS):
                events += 1
            run_s, run_full, in_run = 0.0, False, False
    if in_run and (run_full or run_s >= comfort.hard_brake_min_s - HeldFor.EPS):
        events += 1

    dists = [r["nearest_dist"] for r in rows if r["nearest_dist"] != ""]
    ttcs = [r["min_ttc_cv"] for r in rows if r["min_ttc_cv"] != ""]
    return {
        "progress_m": sum(math.hypot(b["x"] - a["x"], b["y"] - a["y"])
                          for a, b in zip(rows, rows[1:])),
        "min_dist_actor": min(dists) if dists else "",
        "min_ttc": min(ttcs) if ttcs else "",
        "time_over_limit_s": time_where(r["speed_over_limit"] for r in rows),
        "max_speed_mps": max(r["v"] for r in rows),
        "max_abs_a_long": max(abs(a) for a in a_long),
        "max_abs_a_lat": max(abs(a) for a in a_lat),
        "max_jerk": max(abs(j) for j in jerk),
        "opposite_lane_time_s": time_where(r["in_opposite_lane"] for r in rows),
        "time_over_comfort_long_s": time_where(a > comfort.a_long_max for a in a_long),
        "time_over_comfort_brake_s": time_where(a < -comfort.brake_max for a in a_long),
        "time_over_comfort_lat_s": time_where(abs(a) > comfort.a_lat_max for a in a_lat),
        "time_over_comfort_jerk_s": time_where(abs(j) > comfort.jerk_max for j in jerk),
        "hard_brake_events": events,
        "hard_brake_with_projection": "",  # needs the RL node to log projection activity
    }
