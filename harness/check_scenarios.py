#!/usr/bin/env python3
"""Check every eval/scenarios/*.yaml against the map (no CARLA server).

  python3 check_scenarios.py [--write eval/scenarios/check_results.csv]

1. start, planner_goal, judge-line centre and actor spawns are on a Driving lane
2. the route_planner route (nearest lane with yaw, Dijkstra) from start to planner_goal
   stays on the main loop lanes and crosses the judge-line segment once
3. no spawn overlap: >= 0.5 m between all vehicle boxes, >= 1.0 m between ego and parked
   (buses by their body; O_power_A for every p x shoulder mode)
4. O: own-lane and passage widths recomputed from the files match the YAML; shoulder cars
   sit on road 8 lane -1; extra_drivable_lanes are Shoulder lanes; t_max_extra_s names a
   grid variable
5. J1: release delay >= 0 for every grid value at both reference ego speeds
6. xodr / graph.yaml hashes match the file header and the YAML
"""

from __future__ import annotations

import argparse
import csv
import glob
import math
import os
import sys

import yaml

import scenario_geom as sg
from judge_rules import Line
import carla
from scenario_geom import DIMS, Geo, RoadFrame, body_dims, box, passage_width

EGO_SPEEDS = (5.56, 9.7)


def load_parked(path):
    with open(path) as handle:
        lines = [l for l in handle if not l.startswith("#")]
    return list(csv.DictReader(lines))


_FRAMES = {}


def road_frame(geo):
    if "o" not in _FRAMES:
        _FRAMES["o"] = RoadFrame(geo.map, 8, (-1, -2, -3, -4), ref_lane=-2)
    return _FRAMES["o"]


def o_widths(geo, bp, bus, rows, ego_w):
    rf = road_frame(geo)
    ext = rf.extent(bus["x"], bus["y"], math.radians(bus["yaw_deg"]), *body_dims(bp))
    s_mid = (ext[0] + ext[1]) / 2
    others = [rf.extent(float(r["x"]), float(r["y"]), math.radians(float(r["yaw_deg"])),
                        *DIMS[r["blueprint"]]) for r in rows if r["lane_id"].endswith("lane-1")]
    passage, _ = passage_width(rf, ext, others)
    return ext[2] - rf.edge(s_mid, -2, "left"), passage, ego_w + 0.6


def check(geo, path, hashes):
    sc = yaml.safe_load(open(path))
    seg, ego = sc["segment"], sc["ego"]
    res = {}

    # 6. hashes (header and body)
    head = open(path).read().split("\n", 3)[:3]
    ok6 = (sc["map"]["xodr_sha256"] == hashes["xodr"] and sc["map"]["graph_sha256"] == hashes["graph"]
           and any(hashes["xodr"] in h for h in head) and any(hashes["graph"] in h for h in head))
    parked_path = os.path.join(os.path.dirname(path), sc["parked"])
    with open(parked_path) as handle:
        first = handle.readline()
    ok6 = ok6 and hashes["xodr"] in first and hashes["graph"] in first
    res["6_hash"] = (ok6, "" if ok6 else "hash mismatch")

    # 1. on Driving lanes
    points = {"start": ego["start"], "planner_goal": ego["planner_goal"], "end_line": seg["end_line"]}
    for a in sc["actors"]:
        if "spawn" in a:
            points[f"{a['id']} spawn"] = a["spawn"]
    off = [k for k, p in points.items() if not geo.on_driving(p["x"], p["y"])]
    res["1_on_lane"] = (not off, ", ".join(off))

    # 2. route
    st, gl = ego["start"], ego["planner_goal"]
    a_lane = geo.nearest_lane_with_yaw(st["x"], st["y"], math.radians(st["yaw_deg"]))
    b_lane = geo.nearest_lane_with_yaw(gl["x"], gl["y"], math.radians(gl["yaw_deg"]))
    lanes = geo.dijkstra(a_lane, b_lane)
    msg = []
    if lanes is None:
        ok2 = False
        msg.append("no route")
    else:
        outside = [l for l in lanes if l not in geo.loop_lanes]
        idx = [geo.loop_lanes.index(l) for l in lanes if l in geo.loop_lanes]
        n = len(geo.loop_lanes)
        in_order = all((b - a) % n == 1 for a, b in zip(idx, idx[1:]))
        s0, _ = geo.project(st["x"], st["y"])
        s1, _ = geo.project(gl["x"], gl["y"])
        if s1 < s0:
            s1 += geo.L
        pts = [p[1:3] for p in geo.route_points(s0, s1, 0.5)]
        line = Line(seg["end_line"]["x"], seg["end_line"]["y"], seg["end_line"]["yaw_deg"],
                    seg["end_line"]["half_width_m"])
        crossings = sum(line.crossed(*a, *b) for a, b in zip(pts, pts[1:]))
        ok2 = not outside and in_order and crossings == 1
        if outside:
            msg.append(f"leaves the loop: {outside}")
        if not in_order:
            msg.append("not in loop order")
        if crossings != 1:
            msg.append(f"judge line crossed {crossings}x")
        msg.append(f"{len(lanes)} lanes")
    res["2_route"] = (ok2, "; ".join(msg))

    # 3. spawn overlap
    vehicles = [("ego", box(st["x"], st["y"], math.radians(st["yaw_deg"]), *DIMS[ego["blueprint"]]))]
    for r in load_parked(parked_path):
        vehicles.append(("parked", box(float(r["x"]), float(r["y"]), math.radians(float(r["yaw_deg"])),
                                       *DIMS[r["blueprint"]])))
    bus_variants = []
    for a in sc["actors"]:
        if "spawn" in a:
            sp = a["spawn"]
            vehicles.append((a["id"], box(sp["x"], sp["y"], math.radians(sp["yaw_deg"]),
                                          *body_dims(a["blueprint"]))))
        if "spawn_by_p" in a:
            bus_variants = [(p, box(v["x"], v["y"], math.radians(v["yaw_deg"]),
                                    *body_dims(a["blueprint"])))
                            for p, v in a["spawn_by_p"].items()]
    shoulder_sets = {"-": []}
    for mode, rel in (sc.get("shoulder_parked") or {}).items():
        rows = load_parked(os.path.join(os.path.dirname(path), rel)) if rel else []
        shoulder_sets[mode] = [("parked", box(float(r["x"]), float(r["y"]),
                                              math.radians(float(r["yaw_deg"])),
                                              *DIMS[r["blueprint"]])) for r in rows]
    if len(shoulder_sets) > 1:
        del shoulder_sets["-"]
    worst, bad = math.inf, []
    variants = [(p, b, m, extra) for p, b in (bus_variants or [(None, None)])
                for m, extra in shoulder_sets.items()]
    for p, bus, mode, extra in variants:
        vs = vehicles + extra + ([(f"bus p={p} ({mode})", bus)] if bus else [])
        for i in range(len(vs)):
            for j in range(i + 1, len(vs)):
                gap = sg.box_gap(vs[i][1], vs[j][1])
                need = 1.0 if "ego" in (vs[i][0], vs[j][0]) and "parked" in (vs[i][0], vs[j][0]) else 0.5
                worst = min(worst, gap)
                if gap < need:
                    bad.append(f"{vs[i][0]}-{vs[j][0]} {gap:.2f} m")
    res["3_overlap"] = (not bad, f"min gap {worst:.2f} m" + (f"; {', '.join(bad[:3])}" if bad else ""))

    # 4. O widths, shoulder cars, judge exceptions
    if sc["family"] == "O":
        msg, ok4 = [], True
        ego_w = DIMS[ego["blueprint"]][1]
        base = load_parked(parked_path)
        bus = sc["actors"][0]
        for w in sc["widths"]:
            if "p" in w:
                sp = bus["spawn_by_p"][str(w["p"])]
                rel = sc["shoulder_parked"][w["shoulder"]]
                rows = base + (load_parked(os.path.join(os.path.dirname(path), rel)) if rel else [])
                tag = f"p={w['p']:g}/{w['shoulder']}"
            else:
                sp, rows, tag = bus["spawn"], base, w["shoulder"]
            own, passage, need = o_widths(geo, bus["blueprint"], sp, rows, ego_w)
            if abs(own - w["own_lane_width_m"]) > 0.02 or abs(passage - w["passage_width_m"]) > 0.02 \
                    or (passage >= need) != w["passable"]:
                ok4 = False
                msg.append(f"{tag}: recomputed own {own:.2f} / passage {passage:.2f} != YAML")
            elif "p" not in w or w["shoulder"] in ("none", "dense_abreast"):
                msg.append(f"{tag}: own {own:.2f} passage {passage:.2f} "
                           f"{'ok' if passage >= need else 'blocked'}")
        all_rows = list(base)
        for rel in (sc.get("shoulder_parked") or {}).values():
            if rel:
                all_rows += load_parked(os.path.join(os.path.dirname(path), rel))
        wrong = 0
        for r in all_rows:
            if r["lane_id"].endswith("lane-1"):
                w = geo.wp(float(r["x"]), float(r["y"]), lane_type=carla.LaneType.Shoulder,
                           project=False)
                wrong += w is None or (w.road_id, w.lane_id) != (8, -1)
        if wrong:
            ok4 = False
            msg.append(f"{wrong} shoulder car(s) not on road 8 lane -1")
        for lane in seg.get("extra_drivable_lanes", []):
            w = geo.map.get_waypoint_xodr(lane["road_id"], lane["lane_id"], 1.0)
            if w is None or w.lane_type != carla.LaneType.Shoulder:
                ok4 = False
                msg.append(f"extra lane {lane} is not a Shoulder")
        extra_t = seg.get("t_max_extra_s")
        if isinstance(extra_t, str) and extra_t.strip("${}") not in sc["grid"]:
            ok4 = False
            msg.append(f"t_max_extra_s {extra_t} is not a grid variable")
        res["4_widths"] = (ok4, "; ".join(msg))
    else:
        res["4_widths"] = (True, "n/a")

    # 5. J1 timing
    cross = [a for a in sc["actors"] if a.get("release", {}).get("type") == "arrival_offset"]
    if cross:
        r = cross[0]["release"]
        bad = []
        for v_e in EGO_SPEEDS:
            for v_o in sc["grid"]["v_o"]:
                for dt in sc["grid"]["dt"]:
                    tau = r["trigger_ego_dist_m"] / v_e + dt - r["opponent_dist_to_conflict_m"] / v_o
                    if tau < 0:
                        bad.append(f"(v_e {v_e}, v_o {v_o}, dt {dt:+g})")
        res["5_timing"] = (not bad, f"{len(bad)} infeasible: {' '.join(bad)}" if bad else "all feasible")
    else:
        res["5_timing"] = (True, "n/a")
    return sc, res


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--dir", default=sg.SCEN)
    parser.add_argument("--write", default=None)
    args = parser.parse_args()
    geo = Geo()
    hashes = {"xodr": sg.sha256(sg.find_xodr() or sg.XODR), "graph": sg.sha256(sg.GRAPH)}
    out, failed = [], 0
    for path in sorted(glob.glob(os.path.join(args.dir, "*.yaml"))):
        sc, res = check(geo, path, hashes)
        row = {"id": sc["id"], **{k: ("PASS" if v[0] else "FAIL") for k, v in res.items()},
               **{k + "_detail": v[1] for k, v in res.items()}}
        failed += sum(not v[0] for v in res.values())
        out.append(row)
        print(f"{sc['id']:10s} " + " ".join(f"{k}={'PASS' if v[0] else 'FAIL'}" for k, v in res.items()))
        for k, v in res.items():
            if v[1] and v[1] != "n/a":
                print(f"           {k}: {v[1]}")
    if args.write:
        with open(args.write, "w", newline="") as handle:
            writer = csv.DictWriter(handle, fieldnames=list(out[0]))
            writer.writeheader()
            writer.writerows(out)
    print(f"{len(out)} scenarios, {failed} failed checks")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
