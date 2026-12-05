"""Director: places the scene and drives the scenario actors (SCRIPT_GUIDELINE sections 4, 6).

A CARLA client that never ticks and never changes settings. Before the stack starts it spawns
the parked cars (physics off) and the scenario actors (waiting); during the episode the
judge's tick hook calls step() and the director releases the actors by their triggers:

  arrival_offset (J1)  release so the opponent reaches the conflict point dt_s after the ego
                       would at its speed when it passes the trigger distance; one
                       set_target_velocity, then a throttle/steer follower at v_o
  ego_t0 (J2)          the lead car starts when the ego gets its first throttle
  lead_brake (G D2)    the lead car starts start_after_s of sim time after the first judged
                       tick (fixed, not ego t0: a policy that waits behind the stopped lead
                       deadlocked with a lead waiting for the ego, 2026-11-18)
  none (O_power_A)     the bus stays (physics off)
  dwell (O_power_B/C)  director_rules.DwellClock, then a follower from standstill
  ttc_go (B-D)         a car / bus holds (hand brake) until the ego's time to ref point (route
                       distance / its speed) is <= ttc_s, then a follower along its path (pull out
                       of a bus bay into the ego lane) at target_speed_mps, accel limited
  pedestrian (P / W)   a walker on a curb-to-curb path (WalkerControl). Released on the first tick
                       where the ego's arrival time at the conflict point (route distance / its
                       speed) is <= the walker's time to the ego lane edge + ttc_s, so it steps
                       into the ego lane ttc_s before the ego would arrive. Modes: cross, stop_mid
                       (stands stop_s at the conflict point), wait (never moves). spawn_mode
                       at_release spawns it at the release tick (jaywalk: no planner sees it
                       before it moves; GT perception has no occlusion), pre spawns it with the scene.
                       profile (11-30): walk (constant), dash (v_slow, then accel to v_fast
                       dash_before_entry_m before the ego lane), stand_dash (from 0 straight to
                       v_fast), hesitate (walk to the ego lane edge, stand hesitate_s, then
                       accel to v_fast). The ttc release uses the profile's time to the lane.
                       after_actor (11-30, junction platoon): instead of the ttc rule, the walker
                       waits until that actor has come within 3 m of after_point and moved more
                       than after_clear_m away from it again (the last car of a platoon has passed)

No actor reacts to the ego. Every release and the actual dt go to the episode events.
Role names start with "eval_" so the stack launch's stale-actor cleanup leaves them alone.
"""

from __future__ import annotations

import csv
import json
import math
import os

import director_rules as D
from judge_rules import Line
from scenario_geom import DIMS

ROLE_PREFIX = "eval_"
CONFLICT_RADIUS_M = 5.0


def resolve(obj, params):
    """Replace "${name}" strings by params[name] (recursively)."""
    if isinstance(obj, str) and obj.startswith("${") and obj.endswith("}"):
        return params[obj[2:-1]]
    if isinstance(obj, dict):
        return {k: resolve(v, params) for k, v in obj.items()}
    if isinstance(obj, list):
        return [resolve(v, params) for v in obj]
    return obj


def load_rows(path):
    with open(path) as handle:
        return list(csv.DictReader(l for l in handle if not l.startswith("#")))


class Route:
    """Map-frame polyline of the ego route (loop s) with a local projection."""

    def __init__(self, geo, s0, s1, step=0.5):
        self.s = []
        self.xy = []
        s = s0
        while s <= s1:
            x, y, _ = geo.point_at(s % geo.L)
            self.s.append(s)
            self.xy.append((x, y))
            s += step
        self.hint = 0

    def project(self, x, y, window=80):
        lo, hi = max(0, self.hint - window), min(len(self.xy), self.hint + window)
        best = min(range(lo, hi), key=lambda i: (self.xy[i][0] - x) ** 2 + (self.xy[i][1] - y) ** 2)
        if best in (lo, hi - 1) and (lo > 0 or hi < len(self.xy)):
            best = min(range(len(self.xy)),
                       key=lambda i: (self.xy[i][0] - x) ** 2 + (self.xy[i][1] - y) ** 2)
        self.hint = best
        return self.s[best]

    def project_global(self, x, y):
        """Projection without touching the ego's search hint (lead car, bus)."""
        best = min(range(len(self.xy)),
                   key=lambda i: (self.xy[i][0] - x) ** 2 + (self.xy[i][1] - y) ** 2)
        return self.s[best]

    def points_from(self, s_from):
        return [p for p, s in zip(self.xy, self.s) if s >= s_from]


class Follower:
    """Throttle / steer controller that holds a speed along a polyline, never reacting to others."""

    def __init__(self, carla, actor, path, wheelbase=2.9, accel_limit=None):
        self.carla, self.actor, self.path = carla, actor, path
        self.wb, self.idx = wheelbase, 0
        self.accel_limit = accel_limit
        self.v_ref = 0.0

    def control(self, state, v_target, dt):
        tf, vel = state.get_transform(), state.get_velocity()
        x, y = tf.location.x, -tf.location.y
        yaw = -math.radians(tf.rotation.yaw)
        fwd = tf.get_forward_vector()
        v = vel.x * fwd.x + vel.y * fwd.y + vel.z * fwd.z
        if self.accel_limit:
            self.v_ref = min(v_target, self.v_ref + self.accel_limit * dt) if v_target > self.v_ref \
                else v_target
        else:
            self.v_ref = v_target
        while self.idx < len(self.path) - 1 and math.dist(self.path[self.idx], (x, y)) < 6.0:
            self.idx += 1
        tx, ty = self.path[min(self.idx, len(self.path) - 1)]
        alpha = math.atan2(ty - y, tx - x) - yaw
        alpha = math.atan2(math.sin(alpha), math.cos(alpha))
        ld = max(4.0, math.dist((tx, ty), (x, y)))
        delta = math.atan2(2.0 * self.wb * math.sin(alpha), ld)
        steer = max(-1.0, min(1.0, -delta / math.radians(35.0)))   # CARLA steer + = right
        err = self.v_ref - v
        if self.v_ref < 0.05:
            ctl = self.carla.VehicleControl(throttle=0.0, brake=1.0, steer=steer)
        elif err >= -0.3:
            ctl = self.carla.VehicleControl(throttle=max(0.0, min(1.0, 0.35 * (self.v_ref > 0.5)
                                                                    + 0.5 * err)),
                                            brake=0.0, steer=steer)
        else:
            ctl = self.carla.VehicleControl(throttle=0.0, brake=min(1.0, -0.3 * err), steer=steer)
        self.actor.apply_control(ctl)
        return v


class Director:
    def __init__(self, carla, world, sc, params, geo, scenario_dir, events):
        self.carla, self.world, self.sc, self.params = carla, world, sc, params
        self.geo, self.dir, self.events = geo, scenario_dir, events
        self.actors = []          # everything this director spawned
        self.behaviours = []
        seg = sc["segment"]["loop_s"]
        # route_from (12-02, departure scenarios): actors spawned far behind the ego start
        self.route = Route(geo, seg.get("route_from", seg["start"]) - 20.0, seg["planner_goal"] + 200.0)
        self.dt_actual = ""
        self._t_first = None      # sim time of the first step() (= first judged tick)
        self.parked_failed = 0
        self.no_parked = False

    # ── scene ─────────────────────────────────────────────────────────────────

    def _ground_z(self, x, y):
        loc = self.carla.Location(x=float(x), y=-float(y), z=80.0)
        hit = self.world.ground_projection(loc, 200.0)
        if hit is not None:
            return hit.location.z
        wp = self.world.get_map().get_waypoint(self.carla.Location(x=float(x), y=-float(y)))
        return wp.transform.location.z

    def _spawn(self, bp_id, x, y, yaw_deg, role, dz=0.25):
        bp = self.world.get_blueprint_library().find(bp_id)
        if bp.has_attribute("role_name"):
            bp.set_attribute("role_name", role)
        tf = self.carla.Transform(
            self.carla.Location(x=float(x), y=-float(y), z=self._ground_z(x, y) + dz),
            self.carla.Rotation(yaw=-float(yaw_deg)))
        actor = self.world.try_spawn_actor(bp, tf)
        if actor is not None:
            self.actors.append(actor)
        return actor

    def spawn_scene(self):
        """Parked cars and scenario actors. Returns an error string or None."""
        rows = load_rows(os.path.join(self.dir, self.sc["parked"]))
        if self.no_parked:
            rows = []        # run option --no-parked (user 2026-11-18): lists kept, nothing spawned
        sh = (self.sc.get("shoulder_parked") or {}).get(self.params.get("shoulder"))
        if sh:
            rows += load_rows(os.path.join(self.dir, sh))
        parked = []
        shifts = []
        for i, r in enumerate(rows):
            a = self._spawn(r["blueprint"], r["x"], r["y"], r["yaw_deg"], f"{ROLE_PREFIX}parked_{i}",
                            dz=0.35)
            for dz in (0.65, 0.95, 1.25):
                # on a steep grade (G8 / loop road 1, up to ~20 %) the body's ends dig into the
                # ground at the centre height + 0.35 m: spawn higher and let it settle (harness fix
                # 2026-11-18 16:40, PROTOCOL 11)
                if a is not None:
                    break
                a = self._spawn(r["blueprint"], r["x"], r["y"], r["yaw_deg"],
                                f"{ROLE_PREFIX}parked_{i}", dz=dz)
                if a is not None:
                    shifts.append({"row": i, "raised_dz_m": dz})
            if a is None and r["lane_id"].endswith("lane-1"):
                # shoulder cars sit against the far edge, where roadside vegetation can block
                # the spawn: move toward the driving lane in 0.15 m steps, up to 0.6 m
                # (harness fix 2026-11-18 01:15, PROTOCOL 11)
                x, y = float(r["x"]), float(r["y"])
                wp = self.world.get_map().get_waypoint(
                    self.carla.Location(x=x, y=-y), project_to_road=True,
                    lane_type=self.carla.LaneType.Driving)
                dx, dy = wp.transform.location.x - x, -wp.transform.location.y - y
                n = math.hypot(dx, dy) or 1.0
                for k in range(1, 5):
                    d = 0.15 * k
                    a = self._spawn(r["blueprint"], x + dx / n * d, y + dy / n * d, r["yaw_deg"],
                                    f"{ROLE_PREFIX}parked_{i}", dz=0.35)
                    if a is not None:
                        shifts.append({"row": i, "shift_m": round(d, 2)})
                        break
            if a is None:
                self.parked_failed += 1
            else:
                a.apply_control(self.carla.VehicleControl(brake=1.0, hand_brake=True))
                parked.append(a)
        self.events.append({"event": "scene", "parked": len(rows) - self.parked_failed,
                            "parked_failed": self.parked_failed, "shoulder_shifts": shifts})
        frozen = list(parked)
        for spec in self.sc["actors"]:
            # general set (G): an actor belongs to some variants only (base has none)
            if "variants" in spec and self.params.get("variant") not in spec["variants"]:
                continue
            spec = resolve(spec, self.params)
            if spec["release"]["type"] == "pedestrian":
                b = self._ped_behaviour(spec)
                if b["actor"] is None and b["spawn_mode"] == "pre":
                    return f"could not spawn {spec['id']} ({spec['blueprint']})"
                self.behaviours.append(b)
                continue
            if "spawn_by_invade" in spec:
                pose = spec["spawn_by_invade"][f"{float(self.params['invade_m']):g}"]
            elif "spawn_by_p" in spec:
                pose = spec["spawn_by_p"][str(float(self.params["p"]))]
            else:
                pose = spec["spawn"]
            # spawn_dz (bus scenarios 11-30): a level spawn of a long body on a steep road needs
            # more than 0.3 m above the ground (half length x grade); it settles before the episode
            actor = self._spawn(spec["blueprint"], pose["x"], pose["y"], pose["yaw_deg"],
                                f"{ROLE_PREFIX}{spec['id']}", dz=float(spec.get("spawn_dz", 0.3)))
            if actor is None:
                return f"could not spawn {spec['id']} ({spec['blueprint']})"
            kind = spec["release"]["type"]
            actor.apply_control(self.carla.VehicleControl(brake=1.0, hand_brake=True))
            if spec.get("physics") is False or kind == "none":
                frozen.append(actor)
            self.behaviours.append(self._behaviour(spec, actor))
        for _ in range(25):                  # settle on the wheels (server ticks: no bridge yet)
            self.world.wait_for_tick(10.0)
        for a in frozen:
            a.set_simulate_physics(False)
        return None

    def _behaviour(self, spec, actor):
        rel = spec["release"]
        b = {"spec": spec, "actor": actor, "kind": rel["type"], "state": "waiting"}
        if b["kind"] == "arrival_offset":
            cp = rel["conflict_point"]
            b["conflict"] = (cp["x"], cp["y"])
            s_start = self.sc["segment"]["loop_s"]["start"]
            b["s_conf"] = s_start + rel["ego_dist_start_to_conflict_m"]
            b["s_trigger"] = b["s_conf"] - rel["trigger_ego_dist_m"]
            b["v_o"] = float(spec["target_speed_mps"])
            b["dt"] = float(rel["dt_s"])
            b["d_o"] = rel["opponent_dist_to_conflict_m"]
            path = spec["path_by_invade"][f"{float(self.params['invade_m']):g}"] \
                if "path_by_invade" in spec else spec["path"]
            b["path"] = [(p["x"], p["y"]) for p in path]
            b["t_ego"] = b["t_opp"] = None
        elif b["kind"] == "ego_t0":
            mode = self.params.get("lead_mode")
            b["mode"] = mode
            b["cfg"] = json.loads(json.dumps(spec["modes"][mode]))
            # test_ext overrides (user 2026-11-18): slow lead speed, stop-go stop duration
            if mode == "slow" and "lead_speed" in self.params:
                b["cfg"]["target_speed_mps"] = float(self.params["lead_speed"])
            if mode == "stopgo" and "stop_s" in self.params:
                b["cfg"]["stop"]["duration_s"] = float(self.params["stop_s"])
            s0 = self.route.project_global(spec["spawn"]["x"], spec["spawn"]["y"])
            b["path"] = self.route.points_from(s0)
        elif b["kind"] == "lead_brake":
            br = spec["brake"]
            b["v_o"] = float(spec["target_speed_mps"])
            b["acc"] = float(spec.get("accel_mps2", 1.5))
            b["s_brake"] = float(br["at_center_loop_s"])
            b["start_after_s"] = float(rel["start_after_s"])
            b["decel"] = float(br["decel_mps2"])
            b["stop_s"] = float(br["stop_s"])
            b["v_then"] = float(br["then_target_speed_mps"])
            s0 = self.route.project_global(spec["spawn"]["x"], spec["spawn"]["y"])
            b["path"] = self.route.points_from(s0)
        elif b["kind"] == "ttc_go":
            b["path"] = [(p["x"], p["y"]) for p in spec["path"]]
            b["v_o"] = float(spec["target_speed_mps"])
            b["acc"] = float(spec.get("accel_mps2", 1.0))
            b["ttc"] = float(rel["ttc_s"])
            b["s_ref"] = self.sc["segment"]["loop_s"]["start"] + rel["ego_dist_start_to_ref_m"]
        elif b["kind"] == "dwell":
            c = rel["dwell_clock_starts"]
            rear = c["bus_rear_line"]
            front = c["a_front_bumper"]["line"]
            b["clock"] = D.DwellClock(
                bus_rear=Line(rear["x"], rear["y"], rear["yaw_deg"], rear["half_width_m"]),
                dwell_s=float(rel["dwell_s"]),
                front_line=Line(front["x"], front["y"], front["yaw_deg"], front["half_width_m"]),
                stop_window_m=c["b_stopped"]["front_bumper_within_m_behind_bus_rear"],
                stop_speed_mps=c["b_stopped"]["speed_below_mps"],
                stop_for_s=c["b_stopped"]["for_sim_s"])
            s0 = self.route.project_global(spec["spawn"]["x"], spec["spawn"]["y"])
            b["path"] = self.route.points_from(s0)
            b["v_o"] = rel["then"]["target_speed_mps"]
            b["acc"] = rel["then"]["max_accel_mps2"]
        return b

    # ── per tick ──────────────────────────────────────────────────────────────

    def step(self, snapshot, ego, t0):
        if not self.behaviours:
            return
        t, dt = snapshot.timestamp.elapsed_seconds, snapshot.timestamp.delta_seconds
        if self._t_first is None:
            self._t_first = t
        es = snapshot.find(ego.id)
        if es is None:
            return
        etf, evel = es.get_transform(), es.get_velocity()
        ex, ey = etf.location.x, -etf.location.y
        efwd = etf.get_forward_vector()
        ev = math.sqrt(evel.x ** 2 + evel.y ** 2 + evel.z ** 2)
        front = ego.bounding_box.location.x + ego.bounding_box.extent.x
        fx, fy = ex + front * efwd.x, ey - front * efwd.y
        s_ego = self.route.project(ex, ey)
        for b in self.behaviours:
            st = snapshot.find(b["actor"].id) if b["actor"] is not None else None
            if st is None and b["kind"] != "pedestrian":
                continue
            getattr(self, "_step_" + b["kind"])(b, st, t, dt, s_ego, ev, (ex, ey), (fx, fy),
                                                t0, snapshot.frame)

    def _step_none(self, *args):
        pass

    def _step_arrival_offset(self, b, st, t, dt, s_ego, ev, exy, fxy, t0, frame):
        # From the trigger on, the ego's arrival time is re-estimated every tick from its
        # current speed and remaining route distance; the opponent is released on the first
        # tick where (ego arrival + dt) <= (opponent travel time), i.e. a release delay <= 0.
        # (Decided 2026-11-18 00:57 after dev: a one-shot estimate 82-107 m out missed dt by
        # 2-15 s because every arm slows for the turn after the trigger.)
        if b["state"] in ("waiting", "armed") and t0 is not None and s_ego >= b["s_trigger"]:
            v_e = max(ev, 0.5)
            t_e = (b["s_conf"] - s_ego) / v_e
            tau = t_e + b["dt"] - b["d_o"] / b["v_o"]
            if b["state"] == "waiting":
                b["state"] = "armed"
                self.events.append({"event": "trigger", "actor": b["spec"]["id"], "frame": frame,
                                    "sim_t": t, "ego_speed": round(ev, 3), "ego_to_conflict_m":
                                    round(b["s_conf"] - s_ego, 2), "release_delay_s": round(tau, 3),
                                    "immediate": tau <= 0})
            if tau <= 0:
                b["release_at"] = t
                b["release_info"] = {"ego_speed": round(ev, 3),
                                     "ego_to_conflict_m": round(b["s_conf"] - s_ego, 2),
                                     "late_s": round(-tau, 3)}
        if b["state"] == "armed" and "release_at" in b and t >= b["release_at"]:
            tf = st.get_transform()
            fwd = tf.get_forward_vector()
            b["actor"].apply_control(self.carla.VehicleControl(hand_brake=False))
            b["actor"].set_target_velocity(self.carla.Vector3D(fwd.x * b["v_o"], fwd.y * b["v_o"], 0.0))
            b["follower"] = Follower(self.carla, b["actor"], b["path"])
            b["follower"].v_ref = b["v_o"]
            b["state"] = "released"
            self.events.append({"event": "release", "actor": b["spec"]["id"], "frame": frame,
                                "sim_t": t, "v_o": b["v_o"], **b.get("release_info", {})})
        if b["state"] == "released":
            b["follower"].control(st, b["v_o"], dt)
        loc = st.get_transform().location
        if b["t_opp"] is None and math.dist((loc.x, -loc.y), b["conflict"]) <= CONFLICT_RADIUS_M:
            b["t_opp"] = t
            if "release_at" in b:
                self.events.append({"event": "opponent_at_conflict", "frame": frame, "sim_t": t,
                                    "travel_s": round(t - b["release_at"], 3),
                                    "planned_s": round(b["d_o"] / b["v_o"], 3)})
        if b["t_ego"] is None and math.dist(exy, b["conflict"]) <= CONFLICT_RADIUS_M:
            b["t_ego"] = t
        if b["t_opp"] is not None and b["t_ego"] is not None and self.dt_actual == "":
            self.dt_actual = round(b["t_opp"] - b["t_ego"], 3)
            self.events.append({"event": "dt_actual", "dt_s": self.dt_actual,
                                "nominal_dt_s": b["dt"], "frame": frame})

    def _step_ego_t0(self, b, st, t, dt, s_ego, ev, exy, fxy, t0, frame):
        if b["state"] == "waiting" and t0 is not None:
            b["actor"].apply_control(self.carla.VehicleControl(hand_brake=False))
            if b["cfg"].get("initial_speed"):
                # departure scenarios (12-02): the buses are already at speed when the ego starts
                v0 = float(b["cfg"]["target_speed_mps"])
                fwd = st.get_transform().get_forward_vector()
                b["actor"].set_target_velocity(self.carla.Vector3D(fwd.x * v0, fwd.y * v0, 0.0))
                b["follower"] = Follower(self.carla, b["actor"], b["path"])
            else:
                b["follower"] = Follower(self.carla, b["actor"], b["path"], accel_limit=1.5)
            b["state"] = "released"
            b["phase"] = "go"
            self.events.append({"event": "release", "actor": b["spec"]["id"], "mode": b["mode"],
                                "frame": frame, "sim_t": t})
        if b["state"] != "released":
            return
        cfg = b["cfg"]
        v_target = float(cfg["target_speed_mps"])
        if b["mode"] == "stopgo":
            loc = st.get_transform().location
            s_lead = self.route.project_global(loc.x, -loc.y)
            if b["phase"] == "go" and s_lead >= cfg["stop"]["center_loop_s"]:
                b["phase"], b["stop_t"] = "stop", t
                self.events.append({"event": "lead_stop", "frame": frame, "sim_t": t})
            if b["phase"] == "stop":
                if t - b["stop_t"] >= cfg["stop"]["duration_s"]:
                    b["phase"] = "go2"
                    self.events.append({"event": "lead_go", "frame": frame, "sim_t": t})
                else:
                    v_target = 0.0
            if b["phase"] == "go2":
                v_target = float(cfg["then_target_speed_mps"])
        b["follower"].control(st, v_target, dt)

    def _step_lead_brake(self, b, st, t, dt, s_ego, ev, exy, fxy, t0, frame):
        """G set disturbance 2: go at v_o start_after_s after the first tick; at s_brake (lead centre) brake at a fixed
        decel to a stop (speed commanded by set_target_velocity each tick, brake applied), hold
        stop_s, then go again at v_then."""
        if b["state"] == "waiting" and t - self._t_first >= b["start_after_s"]:
            b["actor"].apply_control(self.carla.VehicleControl(hand_brake=False))
            b["follower"] = Follower(self.carla, b["actor"], b["path"], accel_limit=b["acc"])
            b["state"], b["phase"] = "released", "go"
            self.events.append({"event": "release", "actor": b["spec"]["id"], "frame": frame,
                                "sim_t": t, "ego_t0_seen": t0 is not None})
        if b["state"] != "released":
            return
        tf = st.get_transform()
        loc, fwd = tf.location, tf.get_forward_vector()
        vel = st.get_velocity()
        v = vel.x * fwd.x + vel.y * fwd.y + vel.z * fwd.z
        if b["phase"] == "go":
            s_lead = self.route.project_global(loc.x, -loc.y)
            if s_lead >= b["s_brake"]:
                b["phase"], b["brake_t"], b["v_brake"] = "brake", t, v
                gap = math.dist(exy, (loc.x, -loc.y))
                self.events.append({"event": "lead_brake", "frame": frame, "sim_t": t,
                                    "lead_speed": round(v, 3), "decel": b["decel"],
                                    "ego_speed": round(ev, 3), "centre_gap_m": round(gap, 2),
                                    "headway_s": round(gap / ev, 2) if ev > 0.1 else ""})
        if b["phase"] == "brake":
            v_cmd = max(0.0, b["v_brake"] - b["decel"] * (t - b["brake_t"]))
            if v_cmd <= 0.0:
                b["phase"], b["stop_t"] = "stop", t
                self.events.append({"event": "lead_stopped", "frame": frame, "sim_t": t,
                                    "brake_s": round(t - b["brake_t"], 3)})
            else:
                b["actor"].set_target_velocity(self.carla.Vector3D(fwd.x * v_cmd, fwd.y * v_cmd,
                                                                   fwd.z * v_cmd))
                b["follower"].control(st, v_cmd, dt)
                b["follower"].v_ref = v_cmd
                return
        if b["phase"] == "stop":
            if t - b["stop_t"] >= b["stop_s"]:
                b["phase"] = "go2"
                b["follower"].v_ref = 0.0
                self.events.append({"event": "lead_go", "frame": frame, "sim_t": t})
            else:
                b["actor"].set_target_velocity(self.carla.Vector3D(0.0, 0.0, 0.0))
                b["actor"].apply_control(self.carla.VehicleControl(brake=1.0))
                return
        b["follower"].control(st, b["v_then"] if b["phase"] == "go2" else b["v_o"], dt)

    def _step_dwell(self, b, st, t, dt, s_ego, ev, exy, fxy, t0, frame):
        if b["state"] == "waiting":
            ev_start = b["clock"].step(t, dt, fxy, ev, t0 is not None, frame)
            if ev_start:
                ev_start["actor"] = b["spec"]["id"]
                self.events.append(ev_start)
            if b["clock"].release_due(t):
                b["actor"].apply_control(self.carla.VehicleControl(hand_brake=False))
                b["follower"] = Follower(self.carla, b["actor"], b["path"], wheelbase=5.5,
                                         accel_limit=b["acc"])
                b["state"] = "released"
                self.events.append({"event": "release", "actor": b["spec"]["id"], "frame": frame,
                                    "sim_t": t})
        if b["state"] == "released":
            b["follower"].control(st, b["v_o"], dt)

    def _step_ttc_go(self, b, st, t, dt, s_ego, ev, exy, fxy, t0, frame):
        if b["state"] == "waiting":
            if t0 is None or s_ego > b["s_ref"]:
                return
            t_e = (b["s_ref"] - s_ego) / max(ev, 0.5)
            if t_e > b["ttc"]:
                return
            b["actor"].apply_control(self.carla.VehicleControl(hand_brake=False))
            b["follower"] = Follower(self.carla, b["actor"], b["path"], wheelbase=5.5,
                                     accel_limit=b["acc"])
            b["state"] = "released"
            self.events.append({"event": "release", "actor": b["spec"]["id"], "frame": frame,
                                "sim_t": t, "ego_speed": round(ev, 3),
                                "ego_to_ref_m": round(b["s_ref"] - s_ego, 2),
                                "ego_time_to_ref_s": round(t_e, 2), "target_ttc_s": b["ttc"]})
        if b["state"] == "released":
            b["follower"].control(st, b["v_o"], dt)

    # ── pedestrians ───────────────────────────────────────────────────────────

    @staticmethod
    def _ped_speed(prof, v_walk, v_now, travelled, d_enter, at_edge_since, t, dt):
        """Commanded walker speed for one tick under a speed profile."""
        kind = prof.get("type", "walk")
        acc, v_fast = float(prof.get("accel", 3.0)), float(prof.get("v_fast", 3.5))
        if kind == "walk":
            return v_walk
        if kind == "dash":
            if travelled < d_enter - float(prof.get("dash_before_entry_m", 1.5)):
                return float(prof.get("v_slow", 0.8))
            return min(v_fast, max(v_now, float(prof.get("v_slow", 0.8))) + acc * dt)
        if kind == "stand_dash":
            return min(v_fast, v_now + acc * dt)
        if kind == "hesitate":
            if at_edge_since is None:
                return v_walk
            if t - at_edge_since < float(prof.get("hesitate_s", 1.5)):
                return 0.0
            return min(v_fast, v_now + acc * dt)
        return v_walk

    def _ped_time_to_entry(self, prof, v_walk, d_enter, d_target=None):
        """Seconds from release to d_target along the path (default: the ego lane edge d_enter;
        hesitate: to the end of the stand there)."""
        d_target = d_enter if d_target is None else d_target
        t, d, v, dt, edge = 0.0, 0.0, 0.0, 0.01, None
        while t < 60.0:
            if prof.get("type") == "hesitate" and d >= d_enter and edge is None:
                edge = t
            stood = prof.get("type") != "hesitate" or (edge is not None and
                                                        t - edge >= float(prof.get("hesitate_s", 1.5)))
            if d >= d_target and stood:
                return t
            if prof.get("type") == "hesitate" and edge is not None and not stood:
                d = max(d, d_enter)
                t += dt
                continue
            v = self._ped_speed(prof, v_walk, v, d, d_enter, edge, t, dt)
            d += v * dt
            t += dt
        return t

    def _spawn_walker(self, spec):
        bp = self.world.get_blueprint_library().find(spec["blueprint"])
        if bp.has_attribute("is_invincible"):
            bp.set_attribute("is_invincible", "false")
        pose = spec["spawn"]
        if bp.has_attribute("role_name"):
            bp.set_attribute("role_name", f"{ROLE_PREFIX}{spec['id']}")
        tf = self.carla.Transform(
            self.carla.Location(x=float(pose["x"]), y=-float(pose["y"]),
                                z=self._ground_z(pose["x"], pose["y"]) + 1.0),
            self.carla.Rotation(yaw=-float(pose["yaw_deg"])))
        actor = self.world.try_spawn_actor(bp, tf)
        if actor is not None:
            self.actors.append(actor)
            actor.apply_control(self.carla.WalkerControl(speed=0.0))
        return actor

    def _ped_behaviour(self, spec):
        rel = spec["release"]
        b = {"spec": spec, "kind": "pedestrian", "state": "waiting", "actor": None,
             "mode": rel["mode"], "spawn_mode": rel.get("spawn_mode", "pre"),
             "path": [(p["x"], p["y"]) for p in spec["path"]], "k": 1,
             "v_p": float(spec["target_speed_mps"]), "ttc": float(rel["ttc_s"]),
             "d_enter": float(rel["lane_entry_dist_m"]),
             "latency": float(rel.get("start_latency_s", 0.0)),
             # the stand at the conflict point belongs to stop_mid only (the YAML carries the
             # index for every mode; cross used it too in the 11-30 smoke run, fixed)
             "stop_k": rel.get("stop_index") if rel["mode"] == "stop_mid" else None,
             "stop_s": float(rel.get("stop_s", 0.0)),
             "enter_k": int(rel["lane_entry_index"]), "t_stop": None,
             "profile": (rel.get("profiles") or {}).get(rel.get("profile", "walk"), {"type": "walk"}),
             # timing "entry": ttc_s = ego time to conflict when the walker enters the ego lane;
             # "conflict" (11-30, running walkers): the walker reaches the conflict point (ego lane
             # centre) ttc_s before the ego would
             "timing": rel.get("timing", "entry"),
             "d_conf": sum(math.dist((spec["path"][i]["x"], spec["path"][i]["y"]),
                                     (spec["path"][i + 1]["x"], spec["path"][i + 1]["y"]))
                           for i in range(min(2, len(spec["path"]) - 1))),
             "v_now": 0.0, "travelled": 0.0, "last_xy": None, "edge_since": None,
             "after": rel.get("after_actor"), "after_pt": rel.get("after_point"),
             "after_clear": float(rel.get("after_clear_m", 4.5)), "after_close": False,
             "after_and_ego": bool(rel.get("after_and_ego", False))}
        s_start = self.sc["segment"]["loop_s"]["start"]
        b["s_conf"] = s_start + rel["ego_dist_start_to_conflict_m"]
        if b["spawn_mode"] == "pre":
            b["actor"] = self._spawn_walker(spec)
        return b

    def _step_pedestrian(self, b, st, t, dt, s_ego, ev, exy, fxy, t0, frame):
        if b["mode"] == "wait" or b["state"] == "done":
            return
        if b["state"] == "waiting":
            if t0 is None or s_ego > b["s_conf"]:
                return
            t_e = (b["s_conf"] - s_ego) / max(ev, 0.5)
            if b["after"]:
                ref = next((o for o in self.behaviours if o["spec"]["id"] == b["after"]), None)
                if ref is None or ref["actor"] is None:
                    return
                loc = ref["actor"].get_location()
                d = math.dist((loc.x, -loc.y), (b["after_pt"]["x"], b["after_pt"]["y"]))
                if d < 3.0:
                    b["after_close"] = True
                if not (b["after_close"] and d > b["after_clear"]):
                    return
            if not b["after"] or b["after_and_ego"]:
                # after_and_ego (JP74f, 12-05): once the car has passed, also wait for the ego timing
                # (the ego stopped for the oncoming cars, so "right behind the last car" let the
                # walker cross 45-55 m ahead of a standing ego)
                if "t_need" not in b:
                    target = b["d_conf"] if b["timing"] == "conflict" else None
                    b["t_need"] = b["latency"] + self._ped_time_to_entry(b["profile"], b["v_p"],
                                                                         b["d_enter"], target)
                if t_e > b["t_need"] + b["ttc"]:
                    return
            if b["actor"] is None:
                b["actor"] = self._spawn_walker(b["spec"])
                if b["actor"] is None:
                    b["state"] = "done"
                    self.events.append({"event": "pedestrian_spawn_failed", "frame": frame,
                                        "sim_t": t})
                    return
            b["state"] = "walking"
            self.events.append({"event": "release", "actor": b["spec"]["id"], "frame": frame,
                                "sim_t": t, "mode": b["mode"], "spawn_mode": b["spawn_mode"],
                                "ego_speed": round(ev, 3),
                                "ego_to_conflict_m": round(b["s_conf"] - s_ego, 2),
                                "ego_time_to_conflict_s": round(t_e, 2),
                                "target_ttc_s": b["ttc"]})
            return
        if st is None:
            return
        loc = st.get_transform().location
        px, py = loc.x, -loc.y
        if b["t_stop"] is not None:                       # stop_mid: standing in the lane
            if t - b["t_stop"] < b["stop_s"]:
                b["actor"].apply_control(self.carla.WalkerControl(speed=0.0))
                return
            b["t_stop"] = None
            b["stop_k"] = None
            self.events.append({"event": "pedestrian_go", "frame": frame, "sim_t": t})
        if b["last_xy"] is not None:
            b["travelled"] += math.dist(b["last_xy"], (px, py))
        b["last_xy"] = (px, py)
        tx, ty = b["path"][b["k"]]
        d = math.hypot(tx - px, ty - py)
        if d < 0.35:
            if b["k"] == b["enter_k"] and b["profile"].get("type") == "hesitate" \
                    and b["edge_since"] is None:
                b["edge_since"] = t
                self.events.append({"event": "pedestrian_hesitate", "frame": frame, "sim_t": t})
            if b["k"] == b["enter_k"] and b["edge_since"] is not None and \
                    t - b["edge_since"] < float(b["profile"].get("hesitate_s", 1.5)):
                b["v_now"] = 0.0
                b["actor"].apply_control(self.carla.WalkerControl(speed=0.0))
                return
            if b["k"] == b["enter_k"]:
                self.events.append({"event": "pedestrian_at_lane", "frame": frame, "sim_t": t,
                                    "ego_to_conflict_m": round(b["s_conf"] - s_ego, 2),
                                    "ego_speed": round(ev, 3),
                                    "ttc_actual_s": round((b["s_conf"] - s_ego) / max(ev, 0.1), 2)
                                    if s_ego < b["s_conf"] else None})
            if b["stop_k"] is not None and b["k"] == b["stop_k"]:
                b["t_stop"] = t
                b["actor"].apply_control(self.carla.WalkerControl(speed=0.0))
                self.events.append({"event": "pedestrian_stop", "frame": frame, "sim_t": t})
                return
            if b["k"] == len(b["path"]) - 1:
                b["state"] = "done"
                b["actor"].apply_control(self.carla.WalkerControl(speed=0.0))
                self.events.append({"event": "pedestrian_done", "frame": frame, "sim_t": t})
                return
            b["k"] += 1
            tx, ty = b["path"][b["k"]]
            d = math.hypot(tx - px, ty - py)
        ux, uy = (tx - px) / max(d, 1e-6), (ty - py) / max(d, 1e-6)
        b["v_now"] = self._ped_speed(b["profile"], b["v_p"], b["v_now"], b["travelled"],
                                     b["d_enter"], b["edge_since"], t, dt)
        b["actor"].apply_control(self.carla.WalkerControl(
            direction=self.carla.Vector3D(ux, -uy, 0.0), speed=b["v_now"]))

    # ── teardown ──────────────────────────────────────────────────────────────

    def destroy(self, client):
        ids = [a.id for a in self.actors]
        if ids:
            client.apply_batch([self.carla.command.DestroyActor(i) for i in ids])
        self.actors = []
