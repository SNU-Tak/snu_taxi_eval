#!/usr/bin/env python3
"""Pedestrian scenarios on map v3.3 (user 2026-11-30): crosswalks (P) and a jaywalk (W).

  python3 build_ped_scenarios.py   -> scenarios/pedestrian/<id>.yaml, parked/, figs/
                                      configs/ped_v33_v1.csv + .sha256

P<cw>: one scenario per crosswalk on the main loop (302 test crosswalk, 03 / 04 around J17, 06 near
       J54, 07 at the J74 entry, 09 at the ICEE stop). A walker waits on the sidewalk 0.8 m past
       the marking (spawned with the scene) and crosses along the marking.
       configs: cross from the right / left curb x ttc {6, 4, 2.5} s; stop_mid (right curb,
       ttc 4 s, stands 5 s at the ego lane centre, T_max + 5 s); wait (right curb, never crosses).
W200:  jaywalk mid-block at loop s 200 (-2 %), from the parking lane (road 3 lane -2) through a
       gap left between parked cars, 1.5 m/s, spawned at the release tick (GT perception has no
       occlusion, so a walker standing between the cars would be seen early); ttc {3, 2, 1.5} s.
ttc = the ego's time to the conflict point (route distance / its speed) when the walker reaches the
ego lane edge (director.py pedestrian release).
Accelerating walkers (11-30) at P302, P06, W200: profile dash (0.8 m/s, then 3 m/s^2 to 3.5 m/s
1.5 m before the ego lane), stand_dash (from standstill to 3.5 m/s), hesitate (walks to the ego
lane edge, stands 1.5 s, then runs); right curb, ttc {4, 2.5} s at the moment it enters the lane. The segment runs 80 m before the conflict point to
30 m past it, moved past a junction when the line would fall inside one.
"""

import csv
import hashlib
import json
import math
import os
import random

import yaml

import build_scenarios as BS
import scenario_geom as sg

OUT = os.path.join(sg.SCEN, "pedestrian")
CFG = sg.CONFIGS
# crosswalk markings as placed in the map package (map v3.3): assets/carla_assets in this repo
ASSETS = os.environ.get("SNU_TAXI_ASSETS", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "assets", "carla_assets"))
GEOMETRY = {  # scenario id -> (placement file, marking name)
    "P302": ("snu_crosswalk_adjust/geometry.json", "SM_SNU_TestCrosswalk"),
    "P03": ("snu_crosswalks/placements.json", "SM_SNU_Crosswalk_03"),
    "P04": ("snu_crosswalks/placements.json", "SM_SNU_Crosswalk_04"),
    "P06": ("snu_crosswalks/placements.json", "SM_SNU_Crosswalk_06"),
    "P07": ("snu_crosswalks/placements.json", "SM_SNU_Crosswalk_07"),
    "P09": ("snu_crosswalks/placements.json", "SM_SNU_Crosswalk_09"),
}
NOTES = {"P302": "302 test crosswalk, steep downhill (-25 %), next to bus stop 302",
         "P03": "before J17 (-10 %)", "P04": "after J17 (-11 %)", "P06": "before J54, flat, curve",
         "P07": "J74 entry, flat, before the left turn", "P09": "ICEE stop, steep uphill (+18 %)"}
WALKER_BP = "walker.pedestrian.0001"
JAY_BP = "walker.pedestrian.0015"
SIDEWALK_M = 0.8            # start / end this far past the marking's sidewalk-to-sidewalk span
LANE_HALF_M = 1.75
BEFORE_M, AFTER_M, JUNCTION_PAST_M = 80.0, 30.0, 15.0
CROSS_TTC = (6.0, 4.0, 2.5)
JAY_TTC = (3.0, 2.0, 1.5)
V_CROSS, V_JAY = 1.25, 1.5
STOP_S = 5.0
JAY_S = 200.0
SPAWN_LATENCY_S = 0.3       # walker spawned in the air settles 0.15 s, moves 0.25 s after control
ORDER_SEED = 20261130
# speed profiles (user 2026-11-30: accelerating pedestrians, all three); director.py _ped_speed
PROFILES = {
    "walk": {"type": "walk"},
    "dash": {"type": "dash", "v_slow": 0.8, "v_fast": 3.5, "accel": 3.0, "dash_before_entry_m": 1.5},
    "stand_dash": {"type": "stand_dash", "v_fast": 3.5, "accel": 3.0},
    "hesitate": {"type": "hesitate", "hesitate_s": 1.5, "v_fast": 3.5, "accel": 3.0},
}
ACCEL_SITES = ("P302", "P06", "W200")
ACCEL_TTC = (4.0, 2.5)
# P302 (user 11-30): running walkers timed at the conflict point instead: the walker reaches the
# ego lane centre LEAD s before the ego would (lane entry timing let them clear the lane ~2-3 s
# before the ego arrived, no reaction needed).
CONFLICT_LEAD = {sid: (1.5, 1.0, 0.5) for sid in ("P302", "P06", "W200")}   # user 11-30: 3 levels, all sites


def rnd(v, n=3):
    return round(float(v), n)


def pt(x, y):
    return {"x": rnd(x), "y": rnd(y)}


class PedBuilder(BS.Builder):
    def out_dir(self, sid):
        return OUT

    def segment(self, s_conf):
        s_start, s_line = s_conf - BEFORE_M, s_conf + AFTER_M
        for jid, a, b, _ in self.spans:
            for k in (-1, 0, 1):                         # junction spans near the wrap
                aa, bb = a + k * self.g.L, b + k * self.g.L
                if aa - 5.0 <= s_line <= bb + 5.0:
                    s_line = bb + JUNCTION_PAST_M
                if aa <= s_start <= bb:
                    s_start = aa - 10.0
        return s_start, s_line

    def walker_actor(self, aid, bp, path, conflict, s_conf, s_start, v, spawn_mode, latency,
                     variants=None):
        sx, sy = path[0]
        hx, hy = path[1][0] - sx, path[1][1] - sy
        entry_d = math.hypot(hx, hy)
        a = {"id": aid, "blueprint": bp,
             "spawn": BS.pose(sx, sy, math.atan2(hy, hx)),
             "path": [pt(x, y) for x, y in path],
             "target_speed_mps": v,
             "release": {"type": "pedestrian", "mode": "${ped_mode}", "spawn_mode": spawn_mode,
                         "ttc_s": "${ttc}", "start_latency_s": latency,
                         "lane_entry_index": 1, "lane_entry_dist_m": rnd(entry_d, 2),
                         "stop_index": 2, "stop_s": STOP_S,
                         "profile": "${profile}", "profiles": PROFILES, "timing": "${timing}",
                         "conflict_point": pt(*conflict),
                         "ego_dist_start_to_conflict_m": rnd(s_conf - s_start, 2)}}
        if variants:
            a["variants"] = variants
        return a

    def crosswalk(self, sid):
        rel, name = GEOMETRY[sid]
        geo = json.load(open(os.path.join(ASSETS, rel)))
        m = next(c for c in (geo if isinstance(geo, list) else geo["items"]) if c["name"] == name)
        cx, cy = m["center_m"][0], -m["center_m"][1]                 # CARLA -> map frame
        ux, uy = m["across_unit"][0], -m["across_unit"][1]
        lo, hi = m["across_interval_m"]
        g = self.g
        s0, _ = g.project(cx, cy)
        px, py, yaw = g.point_at(s0)
        k = (px - cx) * ux + (py - cy) * uy
        conflict = (cx + ux * k, cy + uy * k)                        # marking line x ego lane centre
        s_conf, _ = g.project(*conflict)
        rx, ry = math.sin(yaw), -math.cos(yaw)                       # ego right, map frame
        ends = [(cx + ux * (lo - SIDEWALK_M), cy + uy * (lo - SIDEWALK_M)),
                (cx + ux * (hi + SIDEWALK_M), cy + uy * (hi + SIDEWALK_M))]
        side = {("right" if (e[0] - conflict[0]) * rx + (e[1] - conflict[1]) * ry > 0 else "left"): e
                for e in ends}
        s_start, s_line = self.segment(s_conf)
        notes = [NOTES[sid], f"marking {name}, crossing {hi - lo:.1f} m sidewalk to sidewalk",
                 f"conflict at loop s {s_conf:.1f}, grade "
                 f"{100 * (g.z_at(s_conf + 5) - g.z_at(s_conf - 5)) / 10:+.1f} %"]
        sc = self.frame(sid, "P", s_start, s_line, notes)
        sc["segment"]["t_max_extra_s"] = "${t_extra}"
        actors, paths = [], []
        for sd in ("right", "left"):
            if sd not in side:
                continue
            S = side[sd]
            F = side["left" if sd == "right" else "right"]
            dx, dy = F[0] - S[0], F[1] - S[1]
            n = math.hypot(dx, dy)
            dx, dy = dx / n, dy / n
            entry = (conflict[0] - dx * LANE_HALF_M, conflict[1] - dy * LANE_HALF_M)
            exit_ = (conflict[0] + dx * LANE_HALF_M, conflict[1] + dy * LANE_HALF_M)
            path = [S, entry, conflict, exit_, F]
            paths.append(path)
            actors.append(self.walker_actor(f"ped_{sd}", WALKER_BP, path, conflict, s_conf, s_start,
                                            V_CROSS, "pre", 0.0, variants=[sd]))
        sc["actors"] = actors
        configs = [{"variant": sd, "ped_mode": "cross", "ttc": t, "t_extra": 0.0}
                   for sd in ("right", "left") if sd in side for t in CROSS_TTC]
        configs += [{"variant": "right", "ped_mode": "stop_mid", "ttc": 4.0, "t_extra": STOP_S},
                    {"variant": "right", "ped_mode": "wait", "ttc": 0.0, "t_extra": 0.0}]
        for c in configs:
            c["profile"], c["timing"] = "walk", "entry"
        if sid in CONFLICT_LEAD:
            configs += [{"variant": "right", "ped_mode": "cross", "ttc": t, "t_extra": 0.0, "profile": pr,
                         "timing": "conflict"}
                        for pr in ("dash", "stand_dash", "hesitate") for t in CONFLICT_LEAD[sid]]
        elif sid in ACCEL_SITES:
            configs += [{"variant": "right", "ped_mode": "cross", "ttc": t, "t_extra": 0.0, "profile": pr,
                         "timing": "entry"}
                        for pr in ("dash", "stand_dash", "hesitate") for t in ACCEL_TTC]
        sc["configs"] = configs
        ego0 = g.point_at(s_start)[:2]
        rows = self.parked(sc, s_start, s_line, [ego0], avoid_paths=[(p, 3.0) for p in paths])
        self.finish(sc, rows)
        return sc

    def jaywalk(self):
        g = self.g
        s_conf = JAY_S
        px, py, yaw = g.point_at(s_conf)
        rx, ry = math.sin(yaw), -math.cos(yaw)
        right_out = LANE_HALF_M + 2.5 + 0.3          # inside the parking lane, between the cars
        left_out = LANE_HALF_M + 3.5 + 1.2           # past the opposite lane
        path = [(px + rx * right_out, py + ry * right_out),
                (px + rx * LANE_HALF_M, py + ry * LANE_HALF_M),
                (px, py),
                (px - rx * LANE_HALF_M, py - ry * LANE_HALF_M),
                (px - rx * left_out, py - ry * left_out)]
        s_start, s_line = s_conf - BEFORE_M, s_conf + AFTER_M
        notes = ["jaywalk mid-block from a gap between parked cars (parking lane road 3 lane -2), "
                 f"grade {100 * (g.z_at(s_conf + 5) - g.z_at(s_conf - 5)) / 10:+.1f} %",
                 "walker spawned at the release tick (no early sight of it: GT has no occlusion)",
                 f"release ttc includes a {SPAWN_LATENCY_S} s spawn-to-motion latency"]
        sc = self.frame("W200", "W", s_start, s_line, notes)
        sc["segment"]["t_max_extra_s"] = "${t_extra}"
        sc["actors"] = [self.walker_actor("ped_jay", JAY_BP, path, (px, py), s_conf, s_start, V_JAY,
                                          "at_release", SPAWN_LATENCY_S)]
        sc["configs"] = [{"ped_mode": "cross", "ttc": t, "t_extra": 0.0, "profile": "walk", "timing": "entry"}
                         for t in JAY_TTC]
        sc["configs"] += [{"ped_mode": "cross", "ttc": t, "t_extra": 0.0, "profile": pr, "timing": "conflict"}
                          for pr in ("dash", "stand_dash", "hesitate") for t in CONFLICT_LEAD["W200"]]
        ego0 = g.point_at(s_start)[:2]
        # half width 1.5: no car within 2 m of the walker's line, so it steps out of a gap with
        # parked cars on both sides and is never spawned into a car body
        rows = self.parked(sc, s_start, s_line, [ego0], avoid_paths=[(path, 1.5)])
        self.finish(sc, rows)
        return sc


def sha(path):
    with open(path, "rb") as handle:
        return hashlib.sha256(handle.read()).hexdigest()


def main():
    os.makedirs(os.path.join(OUT, "figs"), exist_ok=True)
    b = PedBuilder()
    b.write_all = True
    b.selected = set()
    scs = [b.crosswalk(sid) for sid in GEOMETRY] + [b.jaywalk()]
    rows = []
    for sc in scs:
        digest = sha(os.path.join(OUT, f"{sc['id']}.yaml"))
        for p in sc["configs"]:
            tag = ",".join(f"{k}={v:g}" if isinstance(v, float) else f"{k}={v}"
                           for k, v in p.items()
                           if k != "t_extra" and not (k == "profile" and v == "walk")
                           and not (k == "timing" and v == "entry"))
            rows.append(dict(config_id=f"{sc['id']}__{tag}", set="ped_v33", scenario_id=sc["id"],
                             family=sc["family"], params_json=json.dumps(p, sort_keys=True),
                             scenario_sha256=digest))
    order = list(range(len(rows)))
    random.Random(ORDER_SEED).shuffle(order)
    for pos, i in enumerate(order):
        rows[i]["order"] = pos
    rows.sort(key=lambda r: r["order"])
    path = os.path.join(CFG, "ped_v33_v1.csv")
    with open(path, "w", newline="") as handle:
        w = csv.DictWriter(handle, fieldnames=("config_id", "set", "order", "scenario_id", "family",
                                               "params_json", "scenario_sha256"))
        w.writeheader()
        w.writerows(rows)
    with open(path + ".sha256", "w") as handle:
        handle.write(f"{sha(path)}  {os.path.basename(path)}\n")
    print(f"{path}: {len(rows)} configs")


if __name__ == "__main__":
    main()
