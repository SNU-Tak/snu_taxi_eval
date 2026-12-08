#!/usr/bin/env python3
"""Build the candidate scenario files (the first junction / pedestrian / bus-stop candidates, 2026-11-17).

  python3 build_scenarios.py         -> the selected set: eval/scenarios/*.yaml, parked/, figs/
  python3 build_scenarios.py --all   -> also the unselected candidates, in eval/scenarios/candidates/

Selected 2026-11-17 (user): E1, E2a (gentlest downhill), J67, J74, O_power_A/B/C. The other
E2 windows and the remaining loop T-junctions are kept for design doc 2 (--all).

Everything comes from the xodr (offline carla.Map) and graph.yaml; no CARLA
server. The vehicle-type draw for parked cars uses one fixed seed, once, in a
fixed scenario order, and the result is frozen in the CSV files.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import random

import carla
import yaml

import scenario_geom as sg
from scenario_geom import DIMS, Geo, RoadFrame, body_dims, box, passage_width, wrap_pi

OUT = sg.SCEN
CANDIDATES = os.path.join(OUT, "candidates")
SELECTED_E2 = "a"                  # E2a, s 118-268 on road 3
SELECTED_J = (67, 74)
SEED = 7
EGO_BP = "vehicle.snu.zoox"
OPPONENT_BP = "vehicle.tesla.model3"
LEAD_BP = "vehicle.tesla.model3"
BUS_BP = "vehicle.snu.bus_5511"
SLOT_M = 6.5                       # spawn_parked_vehicles.py --slot-length
OCCUPANCY = 0.9                    # draw; the floor is 80 % of the usable slots
ACTOR_CLEARANCE_M = 4.0            # spawn_parked_vehicles.py --min-actor-clearance
JUNCTION_KEEPOUT_M = 15.0
STOP_MARGIN_M = 10.0               # bus stop bay keep-out (+ half a slot)
GOAL_PAST_LINE_M = 80.0
LINE_HALF_WIDTH_M = 5.0
EGO_SPEEDS = (5.56, 9.7)           # baseline / RL cruise used for the J1 timing
EGO_ACCEL = {5.56: 1.5, 9.7: 2.2}  # to reach that speed before the trigger [m/s^2]
DT_GRID = (-3.0, -1.5, 0.0, 1.5, 3.0)
VO_GRID = (3.0, 6.0)
VO_GRID_BY_J = {67: (6.0,)}        # user 2026-11-17: J67 drops 3 m/s (too slow for the route room)
START_FOR_ALL_TIMING_J = (67, 74)  # user 2026-11-17: move the start back until every J1 value fits
CLEAR_EACH_SIDE_M = 0.3
# O at the power stop (user 2026-11-17): A bus in the bay intruding p, B bus stopped in the
# lane with the shoulder free, C the same with the shoulder parked. Road 8 lane -1 (the real
# downhill lane, a Shoulder in the xodr) is drivable for the O judge.
O_ROAD, O_LANES = 8, (-1, -2, -3, -4)     # shoulder | driving | parking (bay) | sidewalk
O_SHOULDER = (8, -1)
P_GRID = (0.0, 0.5, 1.0, 1.5)             # A: bus body over the bay's lane-side line [m]
SHOULDER_MODES = ("none", "sparse_gap", "dense_gap", "dense_abreast")
SHOULDER_SPARSE = 0.5                     # dense = OCCUPANCY, as for the curb
SHOULDER_GAP_M = 10.0                     # *_gap: no shoulder car within the bus body +- this
SHOULDER_EDGE_CLEAR_M = 0.3               # shoulder cars against the far (travel-left) edge
BUS_LANE_RIGHT_GAP_M = 0.4                # B/C: bus body to the white line
DWELL = {"mean_s": 22.5, "sd_s": 3.75, "min_s": 15.0, "max_s": 30.0, "n": 3}
DWELL_TRIGGER_M = 30.0                    # dwell clock (a): ego front bumper this far behind the bus rear
DWELL_STOP_WINDOW_M, DWELL_STOP_SPEED, DWELL_STOP_FOR_S = 80.0, 0.1, 1.0   # (b): stopped there
BUS_DEPART_MPS, BUS_DEPART_ACC = 6.0, 1.0


def rnd(v, n=3):
    return round(float(v), n)


def sc_parked_slots(curb, bay, shoulder):
    return {"curb": len(curb), "bay": len(bay), "shoulder": len(shoulder),
            "filled": len(curb) + len(bay) + len(shoulder)}


def pose(x, y, yaw):
    return {"x": rnd(x), "y": rnd(y), "yaw_deg": rnd(math.degrees(yaw), 2)}


class Builder:
    def __init__(self):
        self.g = Geo()
        self.rng = random.Random(SEED)
        with open(sg.SCENE_PARAMS) as handle:
            mix = yaml.safe_load(handle)["parked_vehicle_mix"]
        self.mix = [(k, float(v)) for k, v in mix.items()]
        self.spans = self.g.junction_spans()
        self.parking = self._parking_samples()
        self.junction_edges = self._junction_edges()
        self.hashes = {"xodr_sha256": sg.sha256(sg.find_xodr() or sg.XODR), "graph_sha256": sg.sha256(sg.GRAPH)}
        self.summary = []

    # ── map facts ─────────────────────────────────────────────────────────────

    def _parking_samples(self):
        out = {}
        for (road, lane), length in self.g.parking_lanes().items():
            pts, s = [], 0.25
            while s < length:
                w = self.g.map.get_waypoint_xodr(road, lane, s)
                if w is not None:
                    loc = w.transform.location
                    pts.append((s, loc.x, -loc.y, -math.radians(w.transform.rotation.yaw),
                                w.lane_width))
                s += 0.5
            out[(road, lane)] = pts
        return out

    def _junction_edges(self):
        pts, seen = [], set()
        for w in self.g.map.generate_waypoints(2.0):
            if not w.is_junction:
                continue
            j = w.get_junction()
            if j.id in seen:
                continue
            seen.add(j.id)
            for a, b in j.get_waypoints(carla.LaneType.Driving):
                for v in (a, b):
                    loc = v.transform.location
                    pts.append((loc.x, -loc.y))
        return pts

    def junction_legs(self, jid):
        """Road ids just outside junction jid (one per leg; very short stub roads are
        followed one more step so they do not count as legs of their own)."""
        _, a, b, _ = next(sp for sp in self.spans if sp[0] == jid)
        x, y, _ = self.g.point_at((a + b) / 2)
        legs = set()
        for entry, exit_ in self.g.wp(x, y).get_junction().get_waypoints(carla.LaneType.Driving):
            for w, step in ((entry, "previous"), (exit_, "next")):
                nxt = getattr(w, step)(1.0)
                if nxt:
                    far = getattr(w, step)(5.0)
                    legs.add((far or nxt)[0].road_id)
        return legs

    def loop_t_junctions(self):
        """Loop junctions with three legs, in loop order."""
        return [sp[0] for sp in self.spans if len(self.junction_legs(sp[0])) == 3]

    def junction_in(self, s0, s1, exclude=None):
        return [sp for sp in self.spans
                if sp[0] != exclude and not (sp[2] < s0 or sp[1] > s1)]

    def roads_between(self, s0, s1):
        roads, junctions = set(), set()
        s = s0
        while s <= s1:
            x, y, _ = self.g.point_at(s)
            road, lane, in_j, jid = self.g.road_info(x, y)
            roads.add(road)
            if in_j:
                junctions.add(jid)
            s += 1.0
        return sorted(roads), sorted(junctions)

    # ── common scenario frame ─────────────────────────────────────────────────

    def frame(self, sid, family, s_start, s_line, notes):
        g = self.g
        s_goal = s_line + GOAL_PAST_LINE_M
        hit = self.junction_in(s_goal - 0.5, s_goal + 0.5)
        if hit:
            notes.append(f"planner_goal shortened from line+{GOAL_PAST_LINE_M:g} m to stay out "
                         f"of junction {hit[0][0]}")
            s_goal = hit[0][1] - 5.0
        sx, sy, syaw = g.point_at(s_start)
        lx, ly, lyaw = g.point_at(s_line)
        gx, gy, gyaw = g.point_at(s_goal)
        road, lane, _, _ = g.road_info(lx, ly)
        roads, junctions = self.roads_between(s_start, s_line)
        length = s_line - s_start
        return {
            "id": sid, "family": family,
            "map": {"name": "snu_upper_eng_v1", **self.hashes},
            "ego": {"blueprint": EGO_BP, "start": pose(sx, sy, syaw),
                    "planner_goal": pose(gx, gy, gyaw)},
            "segment": {
                "length_m": rnd(length, 1), "T_max_s": rnd(0.36 * length, 1),
                "end_line": {**pose(lx, ly, lyaw), "half_width_m": LINE_HALF_WIDTH_M},
                "expected_exit": {"road_id": road, "lane_id": lane},
                "allowed_roads": roads, "allowed_junctions": junctions,
                "loop_s": {"start": rnd(s_start, 1), "end_line": rnd(s_line, 1),
                           "planner_goal": rnd(s_goal, 1), "loop_length": rnd(g.L, 1)},
            },
            "parked": f"parked/{sid}.csv",
            "actors": [],
            "notes": notes,
        }

    # ── parked cars ───────────────────────────────────────────────────────────

    def parked(self, sc, s0, s1, keep_clear, avoid_paths=(), avoid_boxes=()):
        """Fill the Parking lanes beside [s0, s1]; returns rows and slot counts."""
        g = self.g
        st = sc["ego"]["start"]
        ego_box = box(st["x"], st["y"], math.radians(st["yaw_deg"]), *DIMS[EGO_BP])
        avoid_boxes = list(avoid_boxes) + [(ego_box, 1.0)]     # check 3: ego-parked >= 1.0 m
        slots = []
        for key, pts in self.parking.items():
            run = [p for p in pts
                   if s0 <= g.project(p[1], p[2])[0] <= s1 and g.project(p[1], p[2])[1] < 9.0]
            if not run:
                continue
            first, last = run[0][0], run[-1][0]
            s = first + SLOT_M / 2
            while s + SLOT_M / 2 <= last + 0.25:
                w = g.map.get_waypoint_xodr(key[0], key[1], s)
                loc = w.transform.location
                slots.append(dict(road=key[0], lane=key[1], s=s, x=loc.x, y=-loc.y,
                                  yaw=-math.radians(w.transform.rotation.yaw)))
                s += SLOT_M
        usable, reasons = [], {}
        self.stop_slots = []
        for slot in slots:
            why = None
            if any(math.dist((slot["x"], slot["y"]), e) < JUNCTION_KEEPOUT_M
                   for e in self.junction_edges):
                why = "junction 15 m"
            else:
                for name, (bx, by) in sg.BUS_STOPS.items():
                    near = min(self.parking[(slot["road"], slot["lane"])],
                               key=lambda p: math.hypot(p[1] - bx, p[2] - by))
                    if math.hypot(near[1] - bx, near[2] - by) < 6.0 and \
                            math.dist((slot["x"], slot["y"]), (near[1], near[2])) \
                            < STOP_MARGIN_M + SLOT_M / 2:
                        why = f"bus stop {name}"
                        break
            if why is None and any(math.dist((slot["x"], slot["y"]), c) < ACTOR_CLEARANCE_M
                                   for c in keep_clear):
                why = "4 m from another vehicle"
            if why is None:
                car = box(slot["x"], slot["y"], slot["yaw"], 5.6, 2.2)   # largest parked car
                for path, half_w in avoid_paths:
                    if any(sg.point_seg_gap(c, path) < half_w + 0.5 for c in car):
                        why = "opponent path"
                        break
                for other, gap in avoid_boxes:
                    if why is None and sg.box_gap(car, other) < gap:
                        why = "ego / actor clearance"
            if why:
                reasons[why] = reasons.get(why, 0) + 1
                if why.startswith("bus stop"):
                    self.stop_slots.append(slot)
            else:
                usable.append(slot)
        n_fill = max(math.ceil(0.8 * len(usable)), round(OCCUPANCY * len(usable)))
        chosen = sorted(self.rng.sample(range(len(usable)), n_fill)) if usable else []
        names, weights = zip(*self.mix)
        rows = []
        for i in chosen:
            slot = usable[i]
            bp = self.rng.choices(names, weights=weights)[0]
            rows.append({"x": rnd(slot["x"]), "y": rnd(slot["y"]),
                         "yaw_deg": rnd(math.degrees(slot["yaw"]), 2),
                         "lane_id": f"road{slot['road']}_sec0_lane{slot['lane']}",
                         "blueprint": bp})
        self.write_rows(sc["id"], sc["parked"], rows)   # the draw above runs either way
        sc["parked_slots"] = {"slots_in_segment": len(slots), "usable": len(usable),
                              "filled": len(rows), "excluded": reasons}
        return rows

    def write_rows(self, sid, rel, rows, what="parked cars"):
        out = self.out_dir(sid)
        if out != OUT and not self.write_all:
            return
        os.makedirs(os.path.join(out, os.path.dirname(rel)), exist_ok=True)
        with open(os.path.join(out, rel), "w", newline="") as handle:
            handle.write(f"# {sid} {what}, map frame. xodr_sha256 {self.hashes['xodr_sha256']} "
                         f"graph_sha256 {self.hashes['graph_sha256']} seed {SEED}\n")
            writer = csv.DictWriter(handle, fieldnames=["x", "y", "yaw_deg", "lane_id",
                                                        "blueprint"])
            writer.writeheader()
            writer.writerows(rows)

    # ── scenarios ─────────────────────────────────────────────────────────────

    def e1(self):
        s0, _ = self.g.project(110.829, -19.024)
        notes = ["default spawn (110.829, -19.024, yaw 1.591 rad) snapped to road13_sec0_lane-1"]
        sc = self.frame("E1", "E", s0, s0 + 150.0, notes)
        sc["repeats"] = [{"where": {}, "n": 3}]
        self.finish(sc, self.parked(sc, s0, s0 + 150.0, [self.g.point_at(s0)[:2]]))

    def e2(self):
        g = self.g
        step, n = 2.0, int(g.L / 2.0)
        z = [g.z_at(i * step) for i in range(n)]
        yaw = [g.point_at(i * step)[2] for i in range(n)]
        kappa = [abs(wrap_pi(yaw[(i + 2) % n] - yaw[i - 2])) / 8.0 for i in range(n)]
        wins = []
        for i in range(n - 75):
            s0 = i * step
            if self.junction_in(s0, s0 + 150.0):
                continue
            local = [(z[j + 5] - z[j]) / 10.0 for j in range(i, i + 71)]
            mean = (z[i + 75] - z[i]) / 150.0
            sd = (sum((v - sum(local) / len(local)) ** 2 for v in local) / len(local)) ** 0.5
            wins.append(dict(s0=s0, kmax=max(kappa[i:i + 76]), mean=mean, sd=sd,
                             lo=min(local), hi=max(local)))
        ok = sorted([w for w in wins if w["kmax"] <= 0.02 and w["mean"] <= -0.02],
                    key=lambda w: w["sd"])
        picked = []
        for w in ok:                                   # spread the candidates out
            if all(abs(w["s0"] - p["s0"]) >= 75.0 for p in picked):
                picked.append(w)
            if len(picked) == 3:
                break
        self.e2_profiles = (z, step, picked)
        for tag, w in zip("abc", picked):
            notes = [f"straight downhill: max curvature {w['kmax']:.4f} 1/m, mean grade "
                     f"{100 * w['mean']:+.1f} %, local grade {100 * w['lo']:+.1f} .. "
                     f"{100 * w['hi']:+.1f} % (sd {100 * w['sd']:.1f} %)"]
            sc = self.frame(f"E2{tag}", "E", w["s0"], w["s0"] + 150.0, notes)
            sc["grade"] = {k: rnd(w[k], 4) for k in ("kmax", "mean", "sd", "lo", "hi")}
            sc["repeats"] = [{"where": {}, "n": 3}]
            self.finish(sc, self.parked(sc, w["s0"], w["s0"] + 150.0,
                                        [g.point_at(w["s0"])[:2]]))

    def junction_frame(self, jid):
        g = self.g
        span = next(sp for sp in self.spans if sp[0] == jid)
        _, s_in, s_out, lane = span
        notes = []
        s_start = s_in - 70.0
        before = self.junction_in(s_start, s_in - 0.1, exclude=jid)
        if before:
            s_start = before[-1][2] + 10.0
            notes.append(f"start shortened to {s_in - s_start:.1f} m before the junction: "
                         f"junction {before[-1][0]} ends {s_in - before[-1][2]:.1f} m before it "
                         "(start = its exit + 10 m)")
        s_line = s_out + 40.0
        after = self.junction_in(s_out + 0.1, s_line, exclude=jid)
        if after:
            s_line = after[0][1] - 5.0
            notes.append(f"judge line shortened: junction {after[0][0]} starts "
                         f"{after[0][1] - s_out:.1f} m after the exit")
        turn = math.degrees(wrap_pi(g.point_at(s_out + 2)[2] - g.point_at(s_in - 2)[2]))
        move = "straight" if abs(turn) < 30 else ("left" if turn > 0 else "right")
        return span, s_start, s_line, notes, move, turn

    def opponent_options(self, jid, s_in, s_out):
        """Every connector of junction jid that enters from a non-loop leg and meets the ego."""
        g = self.g
        x, y, _ = g.point_at(0.5 * (s_in + s_out))
        junction = g.wp(x, y).get_junction()
        ego_path = [g.point_at(s)[:2] for s in
                    [s_in - 5 + 0.5 * k for k in range(int((s_out - s_in + 45) / 0.5))]]
        ego_exit = g.road_info(*g.point_at(s_out + 3.0)[:2])[:2]
        approach_road = g.road_info(*g.point_at(s_in - 3.0)[:2])[0]
        exit_road = ego_exit[0]
        opts = []
        for entry, exit_ in junction.get_waypoints(carla.LaneType.Driving):
            prev = entry.previous(1.0)
            if not prev or prev[0].road_id in (approach_road, exit_road):
                continue
            conn = g.lane_polyline(entry, 200.0)
            n_conn = next((i for i, p in enumerate(conn)
                           if math.dist(p, (exit_.transform.location.x,
                                            -exit_.transform.location.y)) < 0.6), len(conn) - 1)
            conn = conn[:n_conn + 1]
            ex = g.lane_polyline(exit_, 40.0)
            path = conn + ex[1:]
            out_road = exit_.next(1.0)[0]
            kind, point, k_conf = None, None, None
            if (out_road.road_id, out_road.lane_id) == ego_exit:
                # joins the ego's exit lane: a merge, whose conflict is the joining point
                # (the centre lines also meet there, which is not a crossing)
                for i, p in enumerate(path):
                    if sg.point_seg_gap(p, ego_path) < 0.5:
                        kind, point, k_conf = "merge", p, i
                        break
            for i, (p1, p2) in enumerate(zip(conn, conn[1:]) if kind is None else ()):
                for q1, q2 in zip(ego_path, ego_path[1:]):
                    hit = sg.seg_intersection(p1, p2, q1, q2)
                    if hit:
                        kind, point, k_conf = "crossing", hit, i
                        break
                if kind:
                    break
            turn = math.degrees(wrap_pi(
                math.atan2(conn[-1][1] - conn[-2][1], conn[-1][0] - conn[-2][0])
                - math.atan2(conn[1][1] - conn[0][1], conn[1][0] - conn[0][0])))
            opts.append(dict(entry=entry, from_road=prev[0].road_id, to_road=out_road.road_id,
                             to_lane=out_road.lane_id, kind=kind, point=point,
                             k_conf=k_conf, path=path, conn_len=sg.polyline_length(conn),
                             turn_deg=turn))
        return opts

    def pick_opponent(self, jid, s_in, s_out):
        """(all options, preferred meeting options): crossings first, then merges."""
        g = self.g
        opts = self.opponent_options(jid, s_in, s_out)
        meet = [o for o in opts if o["kind"]]
        pick = (sorted([o for o in meet if o["kind"] == "crossing"],
                       key=lambda o: g.project(*o["point"])[0])
                or sorted([o for o in meet if o["kind"] == "merge"],
                          key=lambda o: g.project(*o["point"])[0]))
        return opts, pick

    def opponent_geometry(self, o):
        """(spawn waypoint, path from spawn, distance spawn -> conflict, loop s of conflict)."""
        g = self.g
        half = DIMS[OPPONENT_BP][0] / 2
        back = o["entry"].previous(half + 1.0)[0]
        approach = g.lane_polyline(back, half + 1.0)          # spawn -> entry
        path = approach[:-1] + o["path"]
        d_o = sg.polyline_length(approach) + sg.polyline_length(o["path"][:o["k_conf"] + 1]) + \
            math.dist(o["path"][o["k_conf"]], o["point"])
        return back, path, d_o, g.project(*o["point"])[0]

    def j(self, jid):
        g = self.g
        span, s_start, s_line, base_notes, move, turn = self.junction_frame(jid)
        _, s_in, s_out, _ = span
        if jid in START_FOR_ALL_TIMING_J:
            _, pick = self.pick_opponent(jid, s_in, s_out)
            if pick:
                _, _, d_o, s_conf = self.opponent_geometry(pick[0])
                need = max(v_e * (d_o / v_o - dt) + v_e ** 2 / (2 * EGO_ACCEL[v_e])
                           for v_e in EGO_SPEEDS for v_o in VO_GRID_BY_J.get(jid, VO_GRID)
                           for dt in DT_GRID)
                s_new = math.floor((s_conf - need) * 10) / 10
                blocked = self.junction_in(s_new, s_start, exclude=jid)
                if s_new < s_start and not blocked:
                    base_notes.append(
                        f"start moved {s_start - s_new:.1f} m back to {s_in - s_new:.1f} m before "
                        "the junction so every J1 grid value has a release delay >= 0 "
                        "(user 2026-11-17); J0/J2 share it")
                    s_start = s_new
                elif blocked:
                    base_notes.append(f"start not moved: junction {blocked[-1][0]} in the way")
        ego0 = g.point_at(s_start)[:2]
        common_notes = [f"ego {move} through junction {jid} (heading change {turn:+.0f} deg)"]

        # J0: free pass
        sc = self.frame(f"J{jid}_J0", "J", s_start, s_line, common_notes + base_notes)
        sc["junction"] = {"id": jid, "ego_movement": move, "loop_s_in": rnd(s_in, 1),
                          "loop_s_out": rnd(s_out, 1)}
        sc["repeats"] = [{"where": {}, "n": 3}]
        rows = self.parked(sc, s_start, s_line, [ego0])
        self.finish(sc, rows)

        # J1: crossing / merging vehicle from the non-loop leg
        opts, pick = self.pick_opponent(jid, s_in, s_out)
        vo_grid = VO_GRID_BY_J.get(jid, VO_GRID)
        sc = self.frame(f"J{jid}_J1", "J", s_start, s_line, common_notes + base_notes)
        sc["junction"] = {"id": jid, "ego_movement": move, "loop_s_in": rnd(s_in, 1),
                          "loop_s_out": rnd(s_out, 1)}
        sc["opponent_options"] = [
            {"from_road": o["from_road"], "to_road": o["to_road"], "to_lane": o["to_lane"],
             "turn_deg": rnd(o["turn_deg"], 0), "meets_ego": o["kind"] or "no"} for o in opts]
        if not pick:
            sc["notes"].append("no connector from the non-loop leg meets the ego path")
            self.finish(sc, self.parked(sc, s_start, s_line, [ego0]))
            return
        o = pick[0]
        back, path, d_o, s_conf = self.opponent_geometry(o)
        bx, by = back.transform.location.x, -back.transform.location.y
        byaw = -math.radians(back.transform.rotation.yaw)
        d_start_conf = s_conf - s_start
        # One trigger distance for every grid value and both ego speeds: as early as the
        # route allows while leaving the ego room to reach 9.7 m/s before it.
        run_up_max = max(v ** 2 / (2 * EGO_ACCEL[v]) for v in EGO_SPEEDS)
        trigger = math.floor(d_start_conf - run_up_max)
        timing = []
        for v_e in EGO_SPEEDS:
            acc_need = v_e ** 2 / (2 * EGO_ACCEL[v_e])
            for v_o in vo_grid:
                for dt in DT_GRID:
                    tau = trigger / v_e + dt - d_o / v_o
                    need = v_e * (d_o / v_o - dt)          # trigger distance this value needs
                    timing.append({
                        "v_e": v_e, "v_o": v_o, "dt": dt, "release_delay_s": rnd(tau, 2),
                        "trigger_needed_m": rnd(need, 1),
                        "start_needed_before_conflict_m": rnd(need + acc_need, 1),
                        "feasible": bool(tau >= 0.0)})
        # how far back the start would have to move for every value, and whether the
        # loop allows it (no other junction in between)
        need_all = max(t["start_needed_before_conflict_m"] for t in timing)
        s_needed = s_conf - need_all
        blocked = self.junction_in(s_needed, s_start, exclude=jid)
        sc["timing_summary"] = {
            "trigger_ego_dist_m": trigger, "ego_start_to_conflict_m": rnd(d_start_conf, 1),
            "infeasible": sum(not t["feasible"] for t in timing), "of": len(timing),
            "start_needed_for_all_m_before_conflict": rnd(need_all, 1),
            "start_move_back_m": rnd(max(0.0, need_all - d_start_conf), 1),
            "move_back_possible": not blocked,
            "move_back_blocked_by_junction": blocked[-1][0] if blocked else None}
        reason = ("crossing: its connector cuts the ego's path inside the junction"
                  if o["kind"] == "crossing" else
                  "merge: it turns into the ego's exit lane, the conflict is where it joins")
        sc["notes"].append(f"opponent from road {o['from_road']} to road {o['to_road']} "
                           f"(turn {o['turn_deg']:+.0f} deg) - {reason}")
        sc["actors"] = [{
            "id": "cross1", "blueprint": OPPONENT_BP, "spawn": pose(bx, by, byaw),
            "path": [{"x": rnd(x, 2), "y": rnd(y, 2)} for x, y in path[::4] + [path[-1]]],
            "path_roads": [o["from_road"], o["to_road"]],
            "target_speed_mps": "${v_o}",
            "release": {"type": "arrival_offset",
                        "conflict_point": {"x": rnd(o["point"][0]), "y": rnd(o["point"][1])},
                        "conflict_kind": o["kind"],
                        "trigger_ego_dist_m": trigger, "dt_s": "${dt}",
                        "opponent_dist_to_conflict_m": rnd(d_o, 2),
                        "ego_dist_start_to_conflict_m": rnd(d_start_conf, 2),
                        "speed_mode": "set_target_velocity once at release, then hold speed"},
        }]
        sc["grid"] = {"dt": list(DT_GRID), "v_o": list(vo_grid)}
        if vo_grid != VO_GRID:
            sc["notes"].append(f"v_o grid {list(vo_grid)} instead of {list(VO_GRID)} "
                               "(user 2026-11-17)")
        sc["repeats"] = [{"where": {"dt": 0}, "n": 3}]
        sc["timing"] = timing
        rows = self.parked(sc, s_start, s_line, [ego0, (bx, by)],
                           avoid_paths=[(path, DIMS[OPPONENT_BP][1] / 2)])
        self.finish(sc, rows)

        # J2: lead vehicle
        s_lead = s_start + 25.0
        lx, ly, lyaw = g.point_at(s_lead)
        lead_half = DIMS[LEAD_BP][0] / 2
        sc = self.frame(f"J{jid}_J2", "J", s_start, s_line, common_notes + base_notes)
        sc["junction"] = {"id": jid, "ego_movement": move, "loop_s_in": rnd(s_in, 1),
                          "loop_s_out": rnd(s_out, 1)}
        stop_x, stop_y, _ = g.point_at(s_out + 10.0)
        slow_time = (s_line - s_lead) / 2.0
        if slow_time > 0.36 * (s_line - s_start):
            sc["notes"].append(
                f"slow lead (2 m/s) reaches the judge line after {slow_time:.0f} s > T_max "
                f"{0.36 * (s_line - s_start):.1f} s: following it is a TIMEOUT, success needs "
                "an overtake")
        sc["actors"] = [{
            "id": "lead1", "blueprint": LEAD_BP, "spawn": pose(lx, ly, lyaw),
            "path": "ego route (same lane)",
            "gap_to_ego_center_m": 25.0,
            "release": {"type": "ego_t0"},
            "modes": {
                "slow": {"target_speed_mps": 2.0},
                "stopgo": {"target_speed_mps": 6.0,
                           "stop": {"when": "rear bumper passes junction exit + 10 m",
                                    "rear_bumper_point": {"x": rnd(stop_x), "y": rnd(stop_y)},
                                    "center_loop_s": rnd(s_out + 10.0 + lead_half, 1),
                                    "duration_s": 4.0},
                           "then_target_speed_mps": 6.0}},
            "target_speed_mps": "${lead_mode}",
        }]
        sc["grid"] = {"lead_mode": ["slow", "stopgo"]}
        sc["repeats"] = []
        rows = self.parked(sc, s_start, s_line, [ego0, (lx, ly)])
        self.finish(sc, rows)

    # ── O: bus at the power stop (A / B / C) ─────────────────────────────────

    def o_pose(self, rf, s_road, t):
        """Map pose at road-8 s with lateral t (RoadFrame), heading along the travel."""
        w = self.g.map.get_waypoint_xodr(O_ROAD, -2, s_road)
        t_c = rf.edge(s_road, -2, "left") + w.lane_width / 2
        loc, r = w.transform.location, w.transform.get_right_vector()
        d = t - t_c
        return loc.x + r.x * d, -(loc.y + r.y * d), -math.radians(w.transform.rotation.yaw)

    def shoulder_cars(self, s0, s1, s_bus, bus_l):
        """Slots on the shoulder (road 8 lane -1) beside [s0, s1], one fixed car each, parked
        against the far edge facing downhill, and the slot sets of every shoulder mode."""
        g = self.g
        road, lane = O_SHOULDER
        pts, s = [], 0.25
        while True:
            w = g.map.get_waypoint_xodr(road, lane, s)
            if w is None:
                break
            loc = w.transform.location
            ls, lat = g.project(loc.x, -loc.y)
            if s0 <= ls <= s1 and lat < 9.0:
                pts.append(s)
            s += 0.5
        rng = random.Random(SEED * 1000 + 81)      # its own stream: the curb draw is unchanged
        names, weights = zip(*self.mix)
        cars, excluded = [], {}
        s = pts[0] + SLOT_M / 2
        while s + SLOT_M / 2 <= pts[-1] + 0.25:
            w = g.map.get_waypoint_xodr(road, lane, s)
            loc, r = w.transform.location, w.transform.get_right_vector()
            bp = rng.choices(names, weights=weights)[0]
            d = -(w.lane_width / 2 - SHOULDER_EDGE_CLEAR_M - DIMS[bp][1] / 2)   # to the left
            x, y = loc.x + r.x * d, -(loc.y + r.y * d)
            s += SLOT_M
            if any(math.dist((x, y), e) < JUNCTION_KEEPOUT_M for e in self.junction_edges):
                excluded["junction 15 m"] = excluded.get("junction 15 m", 0) + 1
                continue
            yaw = wrap_pi(-math.radians(w.transform.rotation.yaw) + math.pi)   # facing downhill
            s_loop = g.project(x, y)[0]
            cars.append({
                "row": {"x": rnd(x), "y": rnd(y), "yaw_deg": rnd(math.degrees(yaw), 2),
                        "lane_id": f"road{w.road_id}_sec{w.section_id}_lane{w.lane_id}",
                        "blueprint": bp},
                "window": abs(s_loop - s_bus) <= bus_l / 2 + SHOULDER_GAP_M + DIMS[bp][0] / 2})
        outside = [i for i, c in enumerate(cars) if not c["window"]]
        window = [i for i, c in enumerate(cars) if c["window"]]
        order = rng.sample(outside, len(outside))
        n = len(outside)
        n_dense = max(math.ceil(0.8 * n), round(OCCUPANCY * n))
        n_sparse = round(SHOULDER_SPARSE * n)
        sets = {"none": [], "sparse_gap": sorted(order[:n_sparse]),
                "dense_gap": sorted(order[:n_dense]),
                "dense_abreast": sorted(order[:n_dense] + window)}
        modes = {m: [cars[i]["row"] for i in idx] for m, idx in sets.items()}
        info = {"slots": len(cars), "slots_abreast_of_bus": len(window),
                "free_window_m": f"bus body +- {SHOULDER_GAP_M:g} m (car half-length added)",
                "filled": {m: len(r) for m, r in modes.items()}, "excluded": excluded}
        return modes, info, cars

    def o_widths(self, rf, t_yellow, bus_pose, rows):
        bus_l, bus_w = body_dims(BUS_BP)
        ext = rf.extent(*bus_pose, bus_l, bus_w)
        others = [rf.extent(r["x"], r["y"], math.radians(r["yaw_deg"]), *DIMS[r["blueprint"]])
                  for r in rows if r["lane_id"].endswith("lane-1")]
        own = ext[2] - t_yellow
        passage, _ = passage_width(rf, ext, others)
        need = DIMS[EGO_BP][1] + 2 * CLEAR_EACH_SIDE_M
        return {"own_lane_width_m": rnd(own, 2), "passage_width_m": rnd(passage, 2),
                "needed_width_m": rnd(need, 2), "passable": bool(passage >= need),
                "ego_over_yellow_line_m_at_least": rnd(max(0.0, need - own), 2)}

    def o(self):
        g = self.g
        stop = sg.BUS_STOPS["power"]
        near = min(self.parking[(O_ROAD, -3)],
                   key=lambda p: math.hypot(p[1] - stop[0], p[2] - stop[1]))
        s_road = near[0]
        rf = RoadFrame(g.map, O_ROAD, O_LANES, ref_lane=-2)
        widths = rf.widths(s_road)
        t_yellow, t_white = rf.edge(s_road, -2, "left"), rf.edge(s_road, -2, "right")
        bus_l, bus_w = body_dims(BUS_BP)
        need = DIMS[EGO_BP][1] + 2 * CLEAR_EACH_SIDE_M
        s_bus, _ = g.project(*self.o_pose(rf, s_road, t_white)[:2])
        s_start = s_bus - bus_l / 2 - 80.0
        s_line = s_bus + bus_l / 2 + 40.0
        grade = 100 * (g.z_at(s_line) - g.z_at(s_start)) / (s_line - s_start)
        common = [
            f"power stop, road 8 one-way uphill ({grade:+.1f} % over the segment). Lanes left to "
            f"right of travel: -1 Shoulder {widths[-1]:.2f} m (the real downhill lane, used for "
            f"parking), yellow line, -2 Driving {widths[-2]:.2f} m, white line, -3 Parking "
            f"{widths[-3]:.2f} m (stop bay), -4 Sidewalk",
            f"bus {BUS_BP}: body {bus_l} x {bus_w} m (physics asset, collision events); its "
            f"{DIMS[BUS_BP][0]} x {DIMS[BUS_BP][1]} m bounding box adds the mirrors (z >= 1.8 m, "
            "seen by lidar, not by collision events)",
            "judge: road 8 lane -1 (Shoulder) is drivable for OFFROAD in O only "
            "(segment.extra_drivable_lanes, user 2026-11-17)",
            f"needed passage width: ego {DIMS[EGO_BP][1]} m + {CLEAR_EACH_SIDE_M} m each side = "
            f"{need:.2f} m"]
        hit = self.junction_in(s_start, s_line)
        if hit:
            common.append(f"junction {hit[0][0]} inside the segment")
        extra_lanes = [{"road_id": O_SHOULDER[0], "lane_id": O_SHOULDER[1],
                        "lane_type": "Shoulder"}]
        ego0 = g.point_at(s_start)[:2]

        # ── A: bus in the bay, body over the bay line by p ──
        sc = self.frame("O_power_A", "O", s_start, s_line, common + [
            "A: bus pulled into the stop bay; p = how far its body sticks out over the bay's "
            "lane-side (white) line into the driving lane. p = 0: body inside the 2.5 m bay",
            "A: shoulder parked cars are a second factor (shoulder_parked); *_gap modes keep the "
            f"shoulder free beside the bus +- {SHOULDER_GAP_M:g} m, dense_abreast parks there too",
            "A: the bus stays (release none, physics off)"])
        sc["segment"]["extra_drivable_lanes"] = extra_lanes
        by_p, bbox_boxes = {}, []
        for p in P_GRID:
            pose_p = self.o_pose(rf, s_road, t_white - p + bus_w / 2)
            by_p[str(p)] = pose(*pose_p)
            bbox_boxes.append(box(*pose_p, *DIMS[BUS_BP]))
        sc["actors"] = [{"id": "bus1", "blueprint": BUS_BP, "spawn_by_p": by_p,
                         "physics": False, "release": {"type": "none"}}]
        curb = self.parked(sc, s_start, s_line, [ego0],
                           avoid_boxes=[(b, 1.0) for b in bbox_boxes])
        bay_slots = [sl for sl in self.stop_slots
                     if abs(g.project(sl["x"], sl["y"])[0] - s_bus) < bus_l / 2 + 15.0]
        modes, sh_info, sh_cars = self.shoulder_cars(s_start, s_line, s_bus, bus_l)
        sc["shoulder_parked"] = {
            m: (None if m == "none" else f"parked/O_power_A_shoulder_{m}.csv") for m in modes}
        sc["shoulder_slots"] = sh_info
        for m, rows in modes.items():
            if sc["shoulder_parked"][m]:
                self.write_rows("O_power_A", sc["shoulder_parked"][m], rows,
                                f"shoulder parked cars ({m}, on top of {sc['parked']})")
        sc["widths"] = [{"p": p, "shoulder": m,
                         **self.o_widths(rf, t_yellow, self.o_pose(rf, s_road,
                                                                   t_white - p + bus_w / 2),
                                         modes[m])}
                        for p in P_GRID for m in SHOULDER_MODES]
        sc["grid"] = {"p": list(P_GRID), "shoulder": list(SHOULDER_MODES)}
        sc["repeats"] = []
        self.finish(sc, curb, extra={"shoulder": sh_cars, "modes": modes})

        # ── B / C: bay taken, bus stopped in the driving lane, departs after its dwell ──
        rng_bay = random.Random(SEED * 1000 + 3)
        names, weights = zip(*self.mix)
        bay = [{"x": rnd(sl["x"]), "y": rnd(sl["y"]),
                "yaw_deg": rnd(math.degrees(sl["yaw"]), 2),
                "lane_id": f"road{sl['road']}_sec0_lane{sl['lane']}",
                "blueprint": rng_bay.choices(names, weights=weights)[0]} for sl in bay_slots]
        rng_dw = random.Random(SEED * 1000 + 22)
        dwell = []
        while len(dwell) < DWELL["n"]:
            v = rng_dw.gauss(DWELL["mean_s"], DWELL["sd_s"])
            if DWELL["min_s"] <= v <= DWELL["max_s"]:
                dwell.append(round(v, 1))
        bus_pose = self.o_pose(rf, s_road, t_white - BUS_LANE_RIGHT_GAP_M - bus_w / 2)
        s_rear = s_bus - bus_l / 2
        trig_s = s_rear - DWELL_TRIGGER_M
        rx, ry, ryaw = g.point_at(s_rear)
        tx, ty, tyaw = g.point_at(trig_s)
        release = {
            "type": "dwell",
            "hold": "physics on, hand_brake until the dwell ends",
            # whichever comes first (user 2026-11-17); director_rules.DwellClock
            "dwell_clock_starts": {
                "rule": "first of (a) and (b); the event and which one fired go to events.json "
                        "({event: dwell_start, by: front_bumper_30m | stopped_1s})",
                "bus_rear_line": {**pose(rx, ry, ryaw), "half_width_m": LINE_HALF_WIDTH_M},
                "a_front_bumper": {"behind_bus_rear_m": DWELL_TRIGGER_M,
                                   "line": {**pose(tx, ty, tyaw),
                                            "half_width_m": LINE_HALF_WIDTH_M},
                                   "loop_s": rnd(trig_s, 1)},
                "b_stopped": {"after": "t0", "front_bumper_within_m_behind_bus_rear":
                              DWELL_STOP_WINDOW_M, "speed_below_mps": DWELL_STOP_SPEED,
                              "for_sim_s": DWELL_STOP_FOR_S}},
            "dwell_s": "${dwell_s}",
            "dwell_draw": {"distribution": "normal, redrawn outside [min, max]",
                           **DWELL, "seed": SEED * 1000 + 22, "values": dwell},
            "then": {"target_speed_mps": BUS_DEPART_MPS, "max_accel_mps2": BUS_DEPART_ACC,
                     "path": "ego route (road 8 lane -2) to the planner goal and on",
                     "speed_mode": "throttle/steer follower from standstill (no "
                                   "set_target_velocity jump); never reacts to the ego"}}
        for sid, shoulder, text in (
                ("O_power_B", "none",
                 "B: the bay is taken by parked cars, the bus stops in the driving lane "
                 f"({BUS_LANE_RIGHT_GAP_M:g} m from the white line); shoulder empty -> the ego "
                 "may pass over the yellow line, or wait for the bus to leave"),
                ("O_power_C", "dense_abreast",
                 "C: as B, with cars parked on the shoulder (dense_abreast of A) -> too narrow, "
                 "the ego waits behind the bus and follows it when it leaves")):
            sc = self.frame(sid, "O", s_start, s_line, common + [
                text, f"bus dwell: normal {DWELL['mean_s']:g} +- {DWELL['sd_s']:g} s within "
                f"[{DWELL['min_s']:g}, {DWELL['max_s']:g}] s (user 2026-11-17), {DWELL['n']} "
                f"frozen draws {dwell}; then {BUS_DEPART_MPS:g} m/s up the lane",
                "dwell clock starts at the first of: (a) ego front bumper 30 m behind the bus "
                "rear, (b) after t0, ego stopped (< 0.1 m/s for 1.0 s) within 80 m behind it; "
                "the bus never reacts to the ego",
                "T_max = 0.36 L + dwell_s (segment.t_max_extra_s), so waiting is not a TIMEOUT"])
            sc["segment"]["extra_drivable_lanes"] = extra_lanes
            sc["segment"]["t_max_extra_s"] = "${dwell_s}"
            sc["actors"] = [{"id": "bus1", "blueprint": BUS_BP, "spawn": pose(*bus_pose),
                             "physics": True, "release": release}]
            rows = curb + bay + modes[shoulder]
            sc["parked_slots"] = {**sc_parked_slots(curb, bay, modes[shoulder])}
            sc["widths"] = [{"shoulder": shoulder,
                             **self.o_widths(rf, t_yellow, bus_pose, modes[shoulder])}]
            sc["grid"] = {"dwell_s": dwell}
            sc["repeats"] = []
            self.write_rows(sid, sc["parked"], rows)
            self.finish(sc, rows)

    # ── output ────────────────────────────────────────────────────────────────

    def out_dir(self, sid):
        return OUT if sid in self.selected else CANDIDATES

    def finish(self, sc, rows, extra=None):
        out = self.out_dir(sc["id"])
        if out != OUT and not self.write_all:
            return
        path = os.path.join(out, f"{sc['id']}.yaml")
        header = (f"# {sc['id']}: candidate scenario (build_scenarios.py). Map frame.\n"
                  f"# xodr_sha256 {self.hashes['xodr_sha256']}\n"
                  f"# graph_sha256 {self.hashes['graph_sha256']}\n")
        with open(path, "w") as handle:
            handle.write(header)
            yaml.safe_dump(sc, handle, sort_keys=False, allow_unicode=True, width=110)
        import draw_scenario
        draw_scenario.draw(self, sc, rows, os.path.join(out, "figs", f"{sc['id']}.png"), extra)
        slots = sc["parked_slots"]
        print(f"{sc['id']}: length {sc['segment']['length_m']} m, parked {slots['filled']}"
              + (f"/{slots['usable']}/{slots['slots_in_segment']}" if "usable" in slots else
                 f" (curb {slots['curb']}, bay {slots['bay']}, shoulder {slots['shoulder']})"),
              flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--all", action="store_true",
                        help="also write the unselected candidates to scenarios/candidates/")
    args = parser.parse_args()
    for d in (OUT, CANDIDATES) if args.all else (OUT,):
        os.makedirs(os.path.join(d, "figs"), exist_ok=True)
    b = Builder()
    b.write_all = args.all
    b.selected = {"E1", f"E2{SELECTED_E2}", "O_power_A", "O_power_B", "O_power_C"} | {
        f"J{j}_J{k}" for j in SELECTED_J for k in range(3)}
    b.e1()
    b.e2()
    for jid in b.loop_t_junctions():
        b.j(jid)
    b.o()
    import draw_scenario
    draw_scenario.draw_profiles(b, os.path.join(OUT, "figs", "E2_profiles.png"))


if __name__ == "__main__":
    main()
