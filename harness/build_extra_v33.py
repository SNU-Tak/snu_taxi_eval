#!/usr/bin/env python3
"""Replacement cases for the 301 stop area (user 2026-12-02), at existing places.

  python3 build_extra_v33.py   -> scenarios/bus_stop/<id>.yaml, scenarios/pedestrian/<id>.yaml,
                                  parked/, configs bus_v33_v2 / ped_v33_v2 / straight_v33_v3 / jct_v33_v7

The 301 stop (B301 x 14, G2 x 7) is out of the official statistics (road surface); 25 new cases
(21 on 12-02, +4 on 12-03 so that the statistics keep >= 200 cases after exclusions):
  (1) <stop>c   Bonc without parked cars (oncoming car beside the stopped bus, nothing parked),
                Bpower / Bmat / Bicee x dt -3 / -4.5 / -6                                   9
  (2) <P>g      three walkers crossing at once (two from the right, 0.8 m apart along the road,
                one from the left), walk, ttc 2.0 / 2.4 / 2.2 s, at P03 P04 P06 P07 P09 P302 W200  7
  (3) <stop>d   the ego departs from the bus bay (passengers picked up): parked cars right before
                and after it, so it has to merge into the lane on its left, where four buses come
                from behind in two pairs (gap 5 / 8 / 12 s between the pairs)                   9
LOOP stays, with no parked cars along the 301 stretch (loop s 195-375, the G2 / B301 range).
D4 (a lead car at 5 km/h for the whole segment, G0 G4-G8) is dropped from the straight set, and the
junction J2 slow lead (2 m/s) from the junction set (user 12-02).
"""

import copy
import csv
import hashlib
import json
import math
import os
import random

import yaml

import build_bus_scenarios as BB
import build_scenarios as BS
import scenario_geom as sg
from scenario_geom import body_dims

BUS_DIR = os.path.join(sg.SCEN, "bus_stop")
PED_DIR = os.path.join(sg.SCEN, "pedestrian")
STR_DIR = os.path.join(sg.SCEN, "straight")
CFG = sg.CONFIGS
STOPS = ("Bpower", "Bmat", "Bicee")
CLR_DT = {sid: (-3.0, -4.5, -6.0) for sid in STOPS}      # -4.5 at Bpower / Bicee too (12-03: >= 200 cases)
GROUP_PEDS = ("P03", "P04", "P06", "P07", "P09", "P302", "W200")
GROUP_TTC = {"r1": 2.0, "r2": 2.4, "l1": 2.2}
GROUP_SHIFT_M = 0.8
DEP_GAPS = {sid: (5.0, 8.0, 12.0) for sid in STOPS}     # 5 s at Bpower / Bicee too (12-03)
DEP_V_BUS = 7.0                 # buses behind: 25 km/h
DEP_BUS1_FRONT_M = 10.0         # first bus front bumper this far behind the ego centre at t0; the
                                # buses are at DEP_V_BUS from t0 (initial_speed; from standstill 30 m
                                # back they never reached the ego, first smoke 12-02)
DEP_PAIR_GAP_M = 8.0            # bumper gap inside a pair
DEP_PARK_GAP_M = {1: 10.0, -1: 1.5}   # bumper gap to the parked car ahead / behind the ego in the bay
                                      # (ahead 1.5 m at first: no lattice path can leave the bay, the
                                      # shortest lateral transition needs ~8 m at the steering limit)
DEP_LINE_M = 100.0
DEP_T_EXTRA_S = 15.0
LOOP_CLEAR = (195.0, 375.0)     # loop s without parked cars on LOOP (301 stretch)
ORDER_SEED = 20261202


def rnd(v, n=3):
    return round(float(v), n)


def sha(path):
    with open(path, "rb") as handle:
        return hashlib.sha256(handle.read()).hexdigest()


def write_yaml(path, sc, what):
    header = (f"# {sc['id']}: {what} (build_extra_v33.py, 2026-12-02). Map frame.\n"
              f"# xodr_sha256 {sc['map']['xodr_sha256']}\n# graph_sha256 {sc['map']['graph_sha256']}\n")
    with open(path, "w") as handle:
        handle.write(header)
        yaml.safe_dump(sc, handle, sort_keys=False, allow_unicode=True, width=110)


def tag(p):
    return ",".join(f"{k}={v:g}" if isinstance(v, float) else f"{k}={v}"
                    for k, v in p.items() if k != "t_extra")


# ── (1) Bonc without parked cars ──────────────────────────────────────────────

def clear_stop(b, sid):
    sc = yaml.safe_load(open(os.path.join(BUS_DIR, f"{sid}.yaml")))
    new = copy.deepcopy(sc)
    new["id"] = f"{sid}c"
    new["notes"] = list(sc["notes"]) + ["12-02: Bonc with no parked cars (user: an oncoming car "
                                        "while the street is empty)"]
    new["parked"] = f"parked/{sid}c.csv"
    new.pop("shoulder_parked", None)
    new.pop("shoulder_info", None)
    new["parked_slots"] = {"filled": 0, "note": "no parked cars"}
    new["configs"] = [{"variant": "Bonc", "dwell_s": BB.DWELL_S, "dt": d, "t_extra": 0.0}
                      for d in CLR_DT[sid]]
    b.write_rows(new["id"], new["parked"], [], what="parked cars (none)")
    write_yaml(os.path.join(BUS_DIR, f"{new['id']}.yaml"), new, "Bonc without parked cars")
    return new


# ── (2) three walkers at once ─────────────────────────────────────────────────

def shift_pt(p, n, d):
    return {**p, "x": rnd(p["x"] + n[0] * d), "y": rnd(p["y"] + n[1] * d)}


def group_ped(pid):
    sc = yaml.safe_load(open(os.path.join(PED_DIR, f"{pid}.yaml")))
    byv = {}
    for a in sc["actors"]:
        if a.get("release", {}).get("type") == "pedestrian":
            for v in a.get("variants", []):
                byv.setdefault(v, a)
    if "right" in byv and "left" in byv:
        right, left = byv["right"], byv["left"]
    else:                     # W200: one jaywalker, all three from its gap between parked cars
        only = [a for a in sc["actors"] if a.get("release", {}).get("type") == "pedestrian"]
        right = left = only[0]
    p0, p1 = right["path"][0], right["path"][-1]
    ux, uy = p1["x"] - p0["x"], p1["y"] - p0["y"]
    norm = math.hypot(ux, uy)
    n = (-uy / norm, ux / norm)                       # along the road, across the walking line
    walkers = []
    l_shift = -GROUP_SHIFT_M / 2 if left is not right else -GROUP_SHIFT_M
    for wid, base, d in (("r1", right, 0.0), ("r2", right, GROUP_SHIFT_M), ("l1", left, l_shift)):
        a = copy.deepcopy(base)
        a["id"] = f"ped_{wid}"
        a["variants"] = ["group"]
        a["spawn"] = shift_pt(a["spawn"], n, d)
        a["path"] = [shift_pt(p, n, d) for p in a["path"]]
        rel = a["release"]
        rel["conflict_point"] = shift_pt(rel["conflict_point"], n, d)
        rel["ttc_s"] = GROUP_TTC[wid]
        rel["mode"], rel["profile"] = "cross", "walk"
        a["blueprint"] = {"r1": "walker.pedestrian.0001", "r2": "walker.pedestrian.0005",
                          "l1": "walker.pedestrian.0008"}[wid]
        walkers.append(a)
    new = copy.deepcopy(sc)
    new["id"] = f"{pid}g"
    new["actors"] = walkers
    new["notes"] = list(sc.get("notes") or []) + [
        "12-02: three walkers at once: two from the right (0.8 m apart along the road), one from the "
        f"left; walk, ttc {GROUP_TTC['r1']} / {GROUP_TTC['r2']} / {GROUP_TTC['l1']} s"]
    timing = sc["configs"][0].get("timing", "entry") if sc.get("configs") else "entry"
    new["configs"] = [{"variant": "group", "ped_mode": "cross", "profile": "walk", "timing": timing,
                       "ttc": GROUP_TTC["r1"], "t_extra": 0.0}]
    write_yaml(os.path.join(PED_DIR, f"{new['id']}.yaml"), new, "three walkers at once")
    return new


# ── (3) departure from the bay with buses coming from behind ──────────────────

def departure(b, sid):
    note, bay, bay_up, extra = BB.STOPS[sid]
    g = b.g
    s_b, _ = g.project(*bay)
    bl, bw = body_dims(BS.BUS_BP)
    el, ew = body_dims(BS.EGO_BP)
    s_line = s_b + DEP_LINE_M
    for jid, a0, a1, _ in b.spans:
        if a0 - 5.0 <= s_line <= a1 + 5.0:
            s_line = a1 + 15.0
    grade = 100 * (g.z_at(s_b + 5) - g.z_at(s_b - 5)) / 10
    lat_park = BB.LANE_HALF + 1.25                      # parking lane centre
    ex, ey, eyaw = b.lat_point(s_b, lat_park)
    notes = [note, f"ego departs from the bay at loop s {s_b:.1f}, grade {grade:+.1f} %",
             "parked cars right before and after the ego: merge into the lane on the left, where "
             "four buses come from behind in two pairs (gap_s between the pairs)"]
    sc = b.frame(f"{sid}d", "B", s_b, s_line, notes)
    if extra:
        sc["segment"]["extra_drivable_lanes"] = extra
    sc["ego"]["start"] = BS.pose(ex, ey, eyaw)
    sc["ego"]["launch_args"] = {"snap_spawn_to_map": "false"}
    sc["segment"]["t_max_extra_s"] = DEP_T_EXTRA_S
    sc["segment"]["T_max_s"] = rnd(0.36 * sc["segment"]["length_m"], 1)
    gaps = DEP_GAPS[sid]
    far = DEP_BUS1_FRONT_M + 4 * bl + 2 * DEP_PAIR_GAP_M + DEP_V_BUS * max(gaps) + 20.0
    sc["segment"]["loop_s"]["route_from"] = rnd(s_b - far, 1)
    dz = rnd(0.3 + 0.5 * bl * abs(grade) / 100.0 + 0.1, 2)
    buses = []
    for gap in gaps:
        d1 = DEP_BUS1_FRONT_M + bl / 2
        d2 = d1 + bl + DEP_PAIR_GAP_M
        d3 = d2 + bl + DEP_V_BUS * gap
        d4 = d3 + bl + DEP_PAIR_GAP_M
        for k, d in enumerate((d1, d2, d3, d4), 1):
            x, y, yaw = g.point_at(s_b - d)
            buses.append({"id": f"flow{k}_gap{gap:g}", "variants": [f"gap{gap:g}"], "blueprint": BS.BUS_BP,
                          "spawn": BS.pose(x, y, yaw), "physics": True, "spawn_dz": dz,
                          "path": "ego route (lane centre)",
                          "release": {"type": "ego_t0", "note": "set_target_velocity to target_speed_mps at t0"},
                          "modes": {"go": {"target_speed_mps": DEP_V_BUS, "initial_speed": True}},
                          "note": f"centre {d:.1f} m behind the ego centre along the route"})
    sc["actors"] = buses
    sc["configs"] = [{"variant": f"gap{gap:g}", "gap_s": gap, "lead_mode": "go",
                      "t_extra": DEP_T_EXTRA_S} for gap in gaps]
    sc["segment"]["t_max_extra_s"] = "${t_extra}"
    # parked: right before and after the ego in the bay, then the usual fill elsewhere
    tight = []
    for sign in (1, -1):
        bp = "vehicle.tesla.model3"
        lc, wc = sg.DIMS[bp]
        x, y, yaw = b.lat_point(s_b + sign * (el / 2 + DEP_PARK_GAP_M[sign] + lc / 2), lat_park)
        w = g.map.get_waypoint(__import__("carla").Location(x=x, y=-y), project_to_road=True,
                               lane_type=__import__("carla").LaneType.Any)
        tight.append({"x": rnd(x), "y": rnd(y), "yaw_deg": rnd(math.degrees(yaw), 2),
                      "lane_id": f"road{w.road_id}_sec{w.section_id}_lane{w.lane_id}", "blueprint": bp})
    rows = b.parked(sc, s_b - 40.0, s_line, [(r["x"], r["y"]) for r in tight])
    rows = tight + [r for r in rows if all(math.dist((r["x"], r["y"]), (t["x"], t["y"])) > 6.0
                                           for t in tight)]
    sc["parked_slots"] = {"filled": len(rows), "note": "2 in the bay around the ego + fill"}
    b.write_rows(sc["id"], sc["parked"], rows)
    write_yaml(os.path.join(BUS_DIR, f"{sc['id']}.yaml"), sc, "departure from the bay")
    return sc, rows


# ── LOOP without parked cars on the 301 stretch ───────────────────────────────

def loop_no301(b):
    path = os.path.join(STR_DIR, "LOOP.yaml")
    sc = yaml.safe_load(open(path))
    src = os.path.join(STR_DIR, "parked/LOOP.csv")              # the full list (v2), rebuilt each time
    lines = open(src).read().splitlines()
    head = [l for l in lines if l.startswith("#")]
    rows = list(csv.DictReader(l for l in lines if not l.startswith("#")))
    keep = [r for r in rows if not (LOOP_CLEAR[0] <= b.g.project(float(r["x"]), float(r["y"]))[0]
                                    <= LOOP_CLEAR[1])]
    rel = "parked/LOOP_no301.csv"
    with open(os.path.join(STR_DIR, rel), "w", newline="") as handle:
        handle.write("\n".join(head + [f"# 12-02: no parked cars at loop s {LOOP_CLEAR[0]:g}-"
                                       f"{LOOP_CLEAR[1]:g} (301 stop stretch, user)"]) + "\n")
        w = csv.DictWriter(handle, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(keep)
    text = open(path).read().replace(f"parked: {sc['parked']}", f"parked: {rel}")
    with open(path, "w") as handle:
        handle.write(text)
    print(f"LOOP: parked {len(rows)} -> {len(keep)} ({rel})")


# ── configs ───────────────────────────────────────────────────────────────────

def write_configs(name, rows, fields):
    path = os.path.join(CFG, name)
    with open(path, "w", newline="") as handle:
        w = csv.DictWriter(handle, fieldnames=fields, restval="")
        w.writeheader()
        w.writerows(rows)
    with open(path + ".sha256", "w") as handle:
        handle.write(f"{sha(path)}  {os.path.basename(path)}\n")
    print(f"{path}: {len(rows)} configs")


def extend(old_name, new_name, drop, new_scs, set_name, family, scen_dir, resha=(), drop_variants=()):
    reader = csv.DictReader(open(os.path.join(CFG, old_name)))
    fields = reader.fieldnames
    rows = [r for r in reader if r["scenario_id"] not in drop
            and json.loads(r["params_json"]).get("variant") not in drop_variants
            and json.loads(r["params_json"]).get("lead_mode") not in drop_variants]
    for r in rows:
        if r["scenario_id"] in resha:
            r["scenario_sha256"] = sha(os.path.join(scen_dir, f"{r['scenario_id']}.yaml"))
    nxt = max((int(r["order"]) for r in rows), default=-1) + 1
    add = []
    for sc in new_scs:
        digest = sha(os.path.join(scen_dir, f"{sc['id']}.yaml"))
        for p in sc["configs"]:
            add.append(dict(config_id=f"{sc['id']}__{tag(p)}", set=set_name, scenario_id=sc["id"],
                            family=family, params_json=json.dumps(p, sort_keys=True),
                            scenario_sha256=digest))
    random.Random(ORDER_SEED).shuffle(add)
    for k, r in enumerate(add):
        r["order"] = nxt + k
    write_configs(new_name, rows + add, fields)


def main():
    b = BB.BusBuilder()
    b.write_all = True
    b.selected = set()
    clr = [clear_stop(b, sid) for sid in STOPS]
    dep = [departure(b, sid)[0] for sid in STOPS]
    grp = [group_ped(pid) for pid in GROUP_PEDS]
    loop_no301(b)
    extend("bus_v33_v1.csv", "bus_v33_v2.csv", {"B301"}, clr + dep, "bus_v33", "B", BUS_DIR)
    extend("ped_v33_v1.csv", "ped_v33_v2.csv", set(), grp, "ped_v33", "P", PED_DIR)
    # D4 (lead at 5 km/h for the whole segment) dropped too (user 2026-12-02)
    extend("straight_v33_v2.csv", "straight_v33_v3.csv", {"G2"}, [], "straight_v33", "G", STR_DIR,
           resha={"LOOP"}, drop_variants={"D4"})
    # J2 slow lead (2 m/s for the whole segment, J17 J54 J67 J74) dropped as well (user 2026-12-02)
    # J74_J0/J1/J2 got road 11 in allowed_roads by hand (12-02, see their notes): refresh the hashes
    extend("jct_v33_v6.csv", "jct_v33_v7.csv", set(), [], "jct_v33", "J", os.path.join(sg.SCEN, "junction"),
           drop_variants={"slow"}, resha={"J74_J0", "J74_J1", "J74_J2"})


if __name__ == "__main__":
    main()
