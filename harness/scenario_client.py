#!/usr/bin/env python3
"""Judge: an independent CARLA client that labels one episode (PROTOCOL section 6).

It reads the world on every tick. It never ticks the world, never changes its
settings and never sends a control to any vehicle; the only actor it creates
is its own collision sensor on the ego.

The zoox reports hits only since its physics assets have "Simulation Generates
Hit Events" on the Vehicle_Base body (2026-11-17); before that a sensor on it
never fired. watch_others=True also puts sensors on every other vehicle and
walker, the workaround used before the fix (it cannot see static scenery).
"""

from __future__ import annotations

import csv
import json
import math
import os
import queue
import threading

import judge_rules as R


# ── map frame <-> CARLA (carla_x = x, carla_y = -y, carla_yaw = -yaw) ─────────

def map_xy(location):
    return location.x, -location.y


def map_yaw(rotation):
    return -math.radians(rotation.yaw)


def carla_location(carla, x, y, z=0.0):
    return carla.Location(x=float(x), y=-float(y), z=float(z))


def wait_for_ego(world, role_name, timeout_s):
    """The ego actor, or None. A new client sees no actors until its first tick."""
    waited = 0.0
    while waited <= timeout_s:
        try:
            snapshot = world.wait_for_tick(2.0)
        except RuntimeError:
            waited += 2.0
            continue
        for actor in world.get_actors().filter("vehicle.*"):
            if actor.attributes.get("role_name") == role_name:
                return actor
        waited += max(snapshot.timestamp.delta_seconds, 0.01)
    return None


BOUNDARY_TOL_M = 0.06


_FIXES = None


def map_fixes():
    """judge_map_fixes.yaml: (seam_tol_m, [polygons in the map frame])."""
    global _FIXES
    if _FIXES is None:
        import yaml
        path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "judge_map_fixes.yaml")
        data = yaml.safe_load(open(path)) if os.path.exists(path) else {}
        _FIXES = (float(data.get("seam_tol_m", 0.0)),
                  [[tuple(p) for p in patch["polygon"]] for patch in data.get("patches", [])])
    return _FIXES


def _in_polygon(x, y, poly):
    inside = False
    for (x0, y0), (x1, y1) in zip(poly, poly[1:] + poly[:1]):
        if (y0 > y) != (y1 > y) and x < x0 + (y - y0) * (x1 - x0) / (y1 - y0):
            inside = not inside
    return inside


class PatchLane:
    """Stands in for a waypoint where judge_map_fixes.yaml says the ground is drivable."""
    road_id = None
    lane_id = None
    is_junction = False


def lane_under(carla, carla_map, location, extra_lanes=None, extra_types=(), tol=True, fixes=True):
    """The drivable waypoint under a point, or None.

    Driving lanes always count. extra_types: lane type names that count everywhere (judge
    default from 2026-11-18: Shoulder and Parking; Sidewalk never). extra_lanes
    {(road_id, lane_id): lane type name} adds single lanes for one scenario (O: road 8 lane -1,
    the Shoulder that is really the downhill lane; user 2026-11-17).
    tol: CARLA reports no lane on a 2.5-5 cm strip at some lane boundaries; a point there counts
    when a drivable lane is within BOUNDARY_TOL_M of it.
    """
    w = _lane_at(carla, carla_map, location, extra_lanes, extra_types)
    if w is not None or not tol:
        return w
    for dx, dy in ((BOUNDARY_TOL_M, 0), (-BOUNDARY_TOL_M, 0), (0, BOUNDARY_TOL_M), (0, -BOUNDARY_TOL_M)):
        p = carla.Location(x=location.x + dx, y=location.y + dy, z=location.z)
        w = _lane_at(carla, carla_map, p, extra_lanes, extra_types)
        if w is not None:
            return w
    if not fixes:
        return None
    seam, patches = map_fixes()
    if any(_in_polygon(location.x, -location.y, poly) for poly in patches):
        return PatchLane()
    if seam > 0.0:              # a thin no-lane strip with drivable ground on both sides
        for dx, dy in ((seam, 0.0), (0.0, seam)):
            a = _lane_at(carla, carla_map, carla.Location(x=location.x + dx, y=location.y + dy,
                                                          z=location.z), extra_lanes, extra_types)
            b = _lane_at(carla, carla_map, carla.Location(x=location.x - dx, y=location.y - dy,
                                                          z=location.z), extra_lanes, extra_types)
            if a is not None and b is not None:
                return a
    return None


def _lane_at(carla, carla_map, location, extra_lanes, extra_types):
    w = carla_map.get_waypoint(location, project_to_road=False,
                               lane_type=carla.LaneType.Driving)
    if w is not None:
        return w
    for type_name in extra_types:
        w = carla_map.get_waypoint(location, project_to_road=False,
                                   lane_type=getattr(carla.LaneType, type_name))
        if w is not None and w.lane_type == getattr(carla.LaneType, type_name):
            return w
    if not extra_lanes:
        return None
    for type_name in sorted(set(extra_lanes.values())):
        w = carla_map.get_waypoint(location, project_to_road=False,
                                   lane_type=getattr(carla.LaneType, type_name))
        if w is not None and (w.road_id, w.lane_id) in extra_lanes:
            return w
    return None


def lane_centerline(carla_map, road_id, lane_id, near_xy, radius_m=25.0, step_m=0.5):
    """Centre line of one lane around a point, as map-frame points ordered along the road."""
    waypoints = [w for w in carla_map.generate_waypoints(step_m)
                 if w.road_id == road_id and w.lane_id == lane_id]
    waypoints.sort(key=lambda w: (w.section_id, w.s))
    points = [map_xy(w.transform.location) for w in waypoints]
    return [p for p in points if math.hypot(p[0] - near_xy[0], p[1] - near_xy[1]) <= radius_m]


class JudgeClient:
    """Judges one episode for one ego actor.

    start() -> run() -> finish(). run() returns the verdict; finish() removes
    the sensor and writes trace.csv and events.json into out_dir.
    """

    TICK_TIMEOUT_S = 10.0   # wall time without a tick before the episode is a SIM_ERROR

    def __init__(self, carla, world, ego, segment: R.Segment, expected_exit, out_dir,
                 limits: R.Limits = R.Limits(), comfort: R.Comfort = R.Comfort(),
                 watch_others=False, extra_drivable_lanes=(), drivable_types=()):
        """extra_drivable_lanes: the YAML's segment.extra_drivable_lanes
        ([{road_id, lane_id, lane_type}]), lanes that do not count as OFFROAD."""
        self.carla, self.world, self.ego = carla, world, ego
        self.extra_lanes = {(int(l["road_id"]), int(l["lane_id"])): l.get("lane_type", "Shoulder")
                            for l in extra_drivable_lanes}
        self.drivable_types = tuple(t for t in drivable_types if t != "Driving")
        self.map = world.get_map()
        self.segment, self.limits, self.comfort = segment, limits, comfort
        self.out_dir = out_dir
        self.watch_others = watch_others
        self.judge = R.Judge(segment, limits)
        self.rows, self.events = [], []
        self.collision_other_type = ""
        road_id, lane_id = expected_exit
        self.exit_line = lane_centerline(
            self.map, road_id, lane_id, (segment.end_line.x, segment.end_line.y))
        if len(self.exit_line) < 2:
            raise ValueError(f"expected exit lane road {road_id} lane {lane_id} does not pass "
                             "within 25 m of the judge line")
        self._ego_box = ego.bounding_box
        self._ticks = queue.Queue()
        self._collisions, self._lock = [], threading.Lock()
        self._sensors, self._tick_id = [], None
        self._others, self._n_actors = [], -1
        self._last = (0, 0.0)
        self._prev_gap = {}     # actor id -> (sim_t, gap) for the front_clear gap trend

    # ── CARLA callbacks (their own threads): only store ───────────────────────

    def _on_collision(self, owner, event):
        """owner = the actor the sensor sits on. Keeps (frame, the ego's counterpart)."""
        other = event.other_actor
        if owner.id == self.ego.id:
            hit = (event.frame, other.type_id if other else "unknown",
                   other.id if other else -1, "ego sensor")
        elif other is not None and other.id == self.ego.id:
            hit = (event.frame, owner.type_id, owner.id, "sensor on the other actor")
        else:
            return   # two other actors touching each other is not the ego's collision
        with self._lock:
            self._collisions.append(hit)

    def start(self):
        blueprint = self.world.get_blueprint_library().find("sensor.other.collision")
        watched = [self.ego]
        if self.watch_others:
            watched += [a for a in self.world.get_actors()
                        if a.id != self.ego.id
                        and a.type_id.split(".")[0] in ("vehicle", "walker")]
        for actor in watched:
            sensor = self.world.spawn_actor(blueprint, self.carla.Transform(), attach_to=actor)
            sensor.listen(lambda event, owner=actor: self._on_collision(owner, event))
            self._sensors.append(sensor)
        self.events.append({"event": "collision sensors", "count": len(self._sensors)})
        self._tick_id = self.world.on_tick(self._ticks.put)

    def finish(self):
        if self._tick_id is not None:
            self.world.remove_on_tick(self._tick_id)
            self._tick_id = None
        for sensor in self._sensors:
            try:
                sensor.stop()
                sensor.destroy()
            except RuntimeError:
                pass  # went with its vehicle
        self._sensors = []
        os.makedirs(self.out_dir, exist_ok=True)
        with open(os.path.join(self.out_dir, "trace.csv"), "w", newline="") as handle:
            writer = csv.DictWriter(handle, fieldnames=R.TRACE_COLUMNS)
            writer.writeheader()
            writer.writerows(self.rows)
        with open(os.path.join(self.out_dir, "events.json"), "w") as handle:
            json.dump(self.events, handle, indent=1)

    # ── main loop ─────────────────────────────────────────────────────────────

    def run(self, external=None, each_tick=None):
        """Judge until the first label.

        external() -> (stack_failure, sim_failure) lets run_batch report a dead
        process; each_tick(snapshot) is the director's hook. Judging runs one
        tick behind the stream so that a collision event, which arrives on
        another channel, is counted on the frame it happened on.
        """
        held = None
        while True:
            try:
                snapshot = self._ticks.get(timeout=self.TICK_TIMEOUT_S)
            except queue.Empty:
                return self._end(self.judge.abort(
                    f"no tick from CARLA for {self.TICK_TIMEOUT_S:g} s of wall time",
                    *self._last))
            try:
                control = self.ego.get_control()
            except RuntimeError:
                return self._end(self.judge.abort(
                    "ego actor is gone", snapshot.frame, snapshot.timestamp.elapsed_seconds))
            failures = external() if external else (None, None)
            if each_tick:
                each_tick(snapshot)
            if held is not None:
                verdict = self._judge_tick(*held)
                if verdict is not None:
                    return self._end(verdict)
            held = (snapshot, control, failures)
            if any(failures):
                # the process is already gone; do not wait for another tick
                verdict = self._judge_tick(*held)
                if verdict is not None:
                    return self._end(verdict)
                held = None

    def _end(self, verdict):
        self.events.append({"event": "verdict", "label": verdict.label, "frame": verdict.frame,
                            "sim_t": verdict.sim_t, "reason": verdict.reason,
                            "pre_t0": verdict.pre_t0})
        return verdict

    def _judge_tick(self, snapshot, control, failures):
        carla, frame = self.carla, snapshot.frame
        sim_t, delta_s = snapshot.timestamp.elapsed_seconds, snapshot.timestamp.delta_seconds
        self._last = (frame, sim_t)
        state = snapshot.find(self.ego.id)
        if state is None:
            return self.judge.abort("ego actor is gone", frame, sim_t)

        tf, vel, acc = state.get_transform(), state.get_velocity(), state.get_acceleration()
        x, y = map_xy(tf.location)
        yaw = map_yaw(tf.rotation)
        fwd, right = tf.get_forward_vector(), tf.get_right_vector()
        speed = math.sqrt(vel.x ** 2 + vel.y ** 2 + vel.z ** 2)
        a_long = acc.x * fwd.x + acc.y * fwd.y + acc.z * fwd.z
        a_lat = -(acc.x * right.x + acc.y * right.y + acc.z * right.z)   # left +

        driving = carla.LaneType.Driving
        centre = lane_under(carla, self.map, tf.location, self.extra_lanes, self.drivable_types)
        corners = self._box_corners(tf, self._ego_box)
        corners_on = tuple(lane_under(carla, self.map, c, self.extra_lanes, self.drivable_types) is not None
                           for c in corners)
        nearest = self.map.get_waypoint(tf.location, project_to_road=True, lane_type=driving)
        lat_offset = ""
        if nearest is not None:
            lane_right = nearest.transform.get_right_vector()
            lane_loc = nearest.transform.location
            lat_offset = -((tf.location.x - lane_loc.x) * lane_right.x
                           + (tf.location.y - lane_loc.y) * lane_right.y)   # left +
        opposite = False
        if centre is not None and not centre.is_junction:
            lane_fwd = centre.transform.get_forward_vector()
            opposite = fwd.x * lane_fwd.x + fwd.y * lane_fwd.y < 0.0

        ego_box = [map_xy(c) for c in corners]
        near_id, near_dist, min_ttc, front_clear = self._nearest_actor(
            snapshot, ego_box, x, y, vel, yaw, sim_t)
        contact = (self._near_type if near_dist != "" and near_dist <= self.judge.limits.contact_gap_m
                   else None)

        with self._lock:
            now = [c for c in self._collisions if c[0] <= frame]
            self._collisions = [c for c in self._collisions if c[0] > frame]
        seen = set()
        for hit_frame, type_id, actor_id, source in now:
            if (hit_frame, actor_id) in seen:
                continue   # one contact reported by both sensors, or several times a frame
            seen.add((hit_frame, actor_id))
            self.events.append({"event": "collision", "frame": hit_frame, "sim_t": sim_t,
                                "other_type": type_id, "other_id": actor_id, "source": source})
            self.collision_other_type = self.collision_other_type or type_id

        had_t0 = self.judge.t0 is not None
        verdict = self.judge.step(R.TickObs(
            frame=frame, sim_t=sim_t, x=x, y=y,
            throttle=control.throttle, brake=control.brake, steer=control.steer,
            corners_on_driving=corners_on,
            road_id=centre.road_id if centre is not None else None,
            is_junction=bool(centre.is_junction) if centre is not None else False,
            exit_lateral_m=R.polyline_distance(x, y, self.exit_line),
            collisions=tuple(c[1] for c in now),
            stack_failure=failures[0], sim_failure=failures[1], delta_s=delta_s,
            speed=speed, front_clear=front_clear, contact=contact))
        if not had_t0 and self.judge.t0 is not None:
            self.events.append({"event": "t0", "frame": frame, "sim_t": sim_t})

        self.rows.append({
            "frame": frame, "sim_t": round(sim_t, 4), "x": round(x, 3), "y": round(y, 3),
            "yaw": round(yaw, 4), "v": round(speed, 3), "a_long": round(a_long, 3),
            "a_lat": round(a_lat, 3), "throttle": control.throttle, "brake": control.brake,
            "steer": control.steer,
            "road_id": centre.road_id if centre is not None else "",
            "lane_id": centre.lane_id if centre is not None else "",
            "is_junction": bool(centre.is_junction) if centre is not None else False,
            "lat_offset_route": round(lat_offset, 3) if lat_offset != "" else "",
            "in_opposite_lane": opposite,
            "speed_over_limit": speed > self.comfort.speed_limit_mps,
            "nearest_actor_id": near_id,
            "nearest_type": self._near_type if near_id != "" else "",
            "nearest_dist": round(near_dist, 3) if near_dist != "" else "",
            "min_ttc_cv": round(min_ttc, 3) if min_ttc != "" else "",
            "front_clear": front_clear,
            "oncoming_gap": self.scene_gaps.get("oncoming_gap", ""),
            "lead_gap": self.scene_gaps.get("lead_gap", ""),
            "lead_ttc": self.scene_gaps.get("lead_ttc", ""),
        })
        return verdict

    def _box_corners(self, tf, box):
        """World locations of the four bounding-box corners at mid height.

        Transform.transform() changes the point it is given, so every corner is
        a new Location.
        """
        return [tf.transform(self.carla.Location(
            box.location.x + sx * box.extent.x, box.location.y + sy * box.extent.y,
            box.location.z)) for sx, sy in ((1, 1), (1, -1), (-1, -1), (-1, 1))]

    FRONT_M, MOVING_MPS, GAP_GROW_MPS = 15.0, 0.5, 0.05

    def _nearest_actor(self, snapshot, ego_box, x, y, ego_vel, yaw=0.0, sim_t=0.0):
        """(nearest id, its box gap, min constant-velocity TTC, front_clear).

        front_clear (general-mode STALL): False while a moving vehicle (> MOVING_MPS) is in front of
        the ego (ahead of its centre along its heading) within FRONT_M box gap and that gap is not
        growing (> GAP_GROW_MPS): waiting behind a lead or yielding to a crossing car is not a stall."""
        if len(snapshot) != self._n_actors:      # something spawned or was destroyed
            self._n_actors = len(snapshot)
            self._others = [
                a for a in self.world.get_actors()
                if a.id != self.ego.id and a.type_id.split(".")[0] in ("vehicle", "walker")]
        near_id, near_dist, min_ttc = "", "", ""
        self._near_type = ""
        front_clear = True
        self.scene_gaps = {}          # G set: box gap to the oncoming car / the lead, lead TTC
        cy, sy = math.cos(yaw), math.sin(yaw)
        for actor in self._others:
            state = snapshot.find(actor.id)
            if state is None:
                continue
            tf = state.get_transform()
            corners = [map_xy(c) for c in self._box_corners(tf, actor.bounding_box)]
            gap = R.box_gap(ego_box, corners)
            if near_dist == "" or gap < near_dist:
                near_id, near_dist, self._near_type = actor.id, gap, actor.type_id
            ox, oy = map_xy(tf.location)
            vel = state.get_velocity()
            ttc = R.ttc_constant_velocity(
                gap, ox - x, oy - y, vel.x - ego_vel.x, -(vel.y - ego_vel.y))
            if ttc is not None and (min_ttc == "" or ttc < min_ttc):
                min_ttc = ttc
            role = actor.attributes.get("role_name", "")
            if role.endswith("oncoming1"):
                self.scene_gaps["oncoming_gap"] = round(gap, 3)
            elif role.endswith("lead1"):
                self.scene_gaps["lead_gap"] = round(gap, 3)
                closing = (ego_vel.x - vel.x) * cy - (ego_vel.y - vel.y) * sy   # along the ego heading
                self.scene_gaps["lead_ttc"] = round(gap / closing, 3) if closing > 0.05 else ""
            if gap <= self.FRONT_M and (ox - x) * cy + (oy - y) * sy > 0.0:
                prev = self._prev_gap.get(actor.id)
                growing = prev is not None and sim_t > prev[0] and \
                    (gap - prev[1]) / (sim_t - prev[0]) > self.GAP_GROW_MPS
                self._prev_gap[actor.id] = (sim_t, gap)
                if math.hypot(vel.x, vel.y) > self.MOVING_MPS and not growing:
                    front_clear = False
        return near_id, near_dist, min_ttc, front_clear

    # ── result ────────────────────────────────────────────────────────────────

    def summary(self):
        """The judge's share of an episodes.csv row."""
        verdict, t0 = self.judge.verdict, self.judge.t0
        out = {
            "label": verdict.label if verdict else "",
            "t0_sim": t0 if t0 is not None else "",
            "t_end_sim": verdict.sim_t if verdict else "",
            "duration_s": verdict.sim_t - t0 if verdict and t0 is not None else "",
            "T_max_s": self.judge.t_max_s,
            "frames_missing": self.judge.frames_missing,
            "pre_t0": bool(verdict.pre_t0) if verdict else "",
            "collision_other_type": self.collision_other_type,
            "notes": verdict.reason if verdict else "",
            "late": "" if self.judge.late is None else self.judge.late,
            "t_arrive_s": "" if self.judge.t_arrive is None else round(self.judge.t_arrive, 2),
            "reached_line": "" if not self.segment.general else self.judge.t_arrive is not None,
            "offroad_s": "" if not self.segment.general else round(self.judge.offroad_s, 2),
            "end_event": self.judge.end_event[:160] if self.segment.general else "",
        }
        out.update(R.summarize(self.rows, t0, self.comfort))
        return out
