#!/usr/bin/env python3
"""Junction crosswalk with an oncoming platoon and a waiting pedestrian (user 2026-11-30).

  python3 build_jp_scenarios.py   -> scenarios/junction_pedestrian/<id>.yaml, parked/, figs/
                                     configs/jp_v33_v1.csv + .sha256

JP17: crosswalk 04 right after J17 (ego straight, -11 %); JP74: crosswalk 07 at the J74 entry
(flat, the ego turns left right after it). Three oncoming cars in the opposite lane (6 m/s, 2 s
apart) cross the marking; a pedestrian waits on the far (opposite-lane) curb until the last car has
passed, then walks (1.4 m/s) over the opposite lane into the ego lane. Each car is released like
J1 (arrival_offset): the last one passes the crosswalk gap_s before the ego would reach it, the
others 2 and 4 s earlier. gap_s in {10.5, 9, 7.5} s gives a pedestrian time-to-ego of about
5.4 / 3.9 / 2.4 s when it steps into the ego lane (measured offset 5.1 s: the last car clears the
walker's line ~1.7 s after reaching it, the walker needs 3.2 s to the ego lane edge).
The pedestrian never reacts to the ego, the cars never react to anything (director rules).
"""

import csv
import hashlib
import json
import math
import os
import random

import build_ped_scenarios as BP
import build_scenarios as BS
import scenario_geom as sg

OUT = os.path.join(sg.SCEN, "junction_pedestrian")
CFG = sg.CONFIGS
SITES = {"JP17": ("P04", "crosswalk 04 right after J17, ego straight"),
         "JP74": ("P07", "crosswalk 07 at the J74 entry, ego turns left right after it")}
N_CARS, HEADWAY_S, V_CAR = 3, 2.0, 6.0
CAR_BPS = ("vehicle.tesla.model3", "vehicle.toyota.prius", "vehicle.audi.a2")
QUEUE0_M, QUEUE_STEP_M = 30.0, 9.0       # car i waits QUEUE0 + i*STEP m before the crosswalk
TRIGGER_M = 115.0
BEFORE_M, AFTER_M = 125.0, 30.0
# measured 11-30 (JP17, gap 7.5): ped time-to-ego at the lane edge = gap - 5.1 s (the last car
# needs ~1.7 s to clear the walker's line, the walker 3.2 s to the ego lane edge)
GAPS = (10.5, 9.0, 7.5)
V_PED, OPP_LAT = 1.4, -3.5
ORDER_SEED = 20261130


def rnd(v, n=3):
    return round(float(v), n)


class JPBuilder(BP.PedBuilder):
    def out_dir(self, sid):
        return OUT

    def lat_point(self, s, lat):
        x, y, yaw = self.g.point_at(s)
        return x + lat * math.sin(yaw), y - lat * math.cos(yaw), yaw

    def site(self, sid):
        cw_id, note = SITES[sid]
        rel_path, name = BP.GEOMETRY[cw_id]
        geo = json.load(open(os.path.join(BP.ASSETS, rel_path)))
        m = next(c for c in (geo if isinstance(geo, list) else geo["items"]) if c["name"] == name)
        cx, cy = m["center_m"][0], -m["center_m"][1]
        ux, uy = m["across_unit"][0], -m["across_unit"][1]
        lo, hi = m["across_interval_m"]
        g = self.g
        s0, _ = g.project(cx, cy)
        px, py, yaw = g.point_at(s0)
        k = (px - cx) * ux + (py - cy) * uy
        conflict = (cx + ux * k, cy + uy * k)
        s_conf, _ = g.project(*conflict)
        rx, ry = math.sin(yaw), -math.cos(yaw)
        ends = [(cx + ux * (lo - BP.SIDEWALK_M), cy + uy * (lo - BP.SIDEWALK_M)),
                (cx + ux * (hi + BP.SIDEWALK_M), cy + uy * (hi + BP.SIDEWALK_M))]
        left = min(ends, key=lambda e: (e[0] - conflict[0]) * rx + (e[1] - conflict[1]) * ry)
        right = max(ends, key=lambda e: (e[0] - conflict[0]) * rx + (e[1] - conflict[1]) * ry)
        dx, dy = right[0] - left[0], right[1] - left[1]
        n = math.hypot(dx, dy)
        dx, dy = dx / n, dy / n
        opp_pt = (conflict[0] - dx * 3.5, conflict[1] - dy * 3.5)       # opposite lane centre
        entry = (conflict[0] - dx * BP.LANE_HALF_M, conflict[1] - dy * BP.LANE_HALF_M)
        exit_ = (conflict[0] + dx * BP.LANE_HALF_M, conflict[1] + dy * BP.LANE_HALF_M)
        ped_path = [left, entry, conflict, exit_, right]

        s_start, s_line = s_conf - BEFORE_M, s_conf + AFTER_M
        for jid, a, b, _ in self.spans:
            if a - 5.0 <= s_line <= b + 5.0:
                s_line = b + BP.JUNCTION_PAST_M
            if a <= s_start <= b:
                s_start = a - 10.0
        grade = 100 * (g.z_at(s_conf + 5) - g.z_at(s_conf - 5)) / 10
        notes = [note, f"crosswalk at loop s {s_conf:.1f}, grade {grade:+.1f} %",
                 f"{N_CARS} oncoming cars {HEADWAY_S:g} s apart at {V_CAR:g} m/s, the last one passes "
                 "the crosswalk gap_s before the ego would; the pedestrian goes once it has passed"]
        sc = self.frame(sid, "JP", s_start, s_line, notes)
        actors = []
        for i in range(N_CARS):
            d_o = QUEUE0_M + i * QUEUE_STEP_M
            ox, oy, oyaw = self.lat_point(s_conf + d_o, OPP_LAT)
            path = [self.lat_point(s_conf + d_o - k * 2.0, OPP_LAT)[:2]
                    for k in range(int((d_o + 60.0) / 2.0) + 1)]
            cp = self.lat_point(s_conf, OPP_LAT)[:2]
            actors.append({
                "id": f"cross_onc{i}", "blueprint": CAR_BPS[i % len(CAR_BPS)],
                "spawn": BS.pose(ox, oy, oyaw + math.pi),
                "path": [{"x": rnd(x), "y": rnd(y)} for x, y in path],
                "target_speed_mps": V_CAR,
                "release": {"type": "arrival_offset", "conflict_point": {"x": rnd(cp[0]), "y": rnd(cp[1])},
                            "conflict_kind": f"oncoming car {i + 1} of {N_CARS} at the crosswalk",
                            "trigger_ego_dist_m": TRIGGER_M, "dt_s": f"${{dt_{i}}}",
                            "opponent_dist_to_conflict_m": d_o,
                            "ego_dist_start_to_conflict_m": rnd(s_conf - s_start, 2),
                            "speed_mode": "set_target_velocity once at release, then hold speed"}})
        ped = self.walker_actor("ped_left", BP.WALKER_BP, ped_path, conflict, s_conf, s_start, V_PED,
                                "pre", 0.0)
        ped["release"]["mode"] = "cross"
        ped["release"]["ttc_s"] = 0.0                    # unused: after_actor decides
        ped["release"]["after_actor"] = f"cross_onc{N_CARS - 1}"
        ped["release"]["after_point"] = {"x": rnd(opp_pt[0]), "y": rnd(opp_pt[1])}
        ped["release"]["after_clear_m"] = 4.5
        actors.append(ped)
        sc["actors"] = actors
        sc["configs"] = [dict({"gap_s": gap, "profile": "walk", "timing": "entry"},
                              **{f"dt_{i}": -(gap + (N_CARS - 1 - i) * HEADWAY_S)
                                 for i in range(N_CARS)}) for gap in GAPS]
        ego0 = g.point_at(s_start)[:2]
        rows = self.parked(sc, s_start, s_line, [ego0], avoid_paths=[(ped_path, 3.0)])
        self.finish(sc, rows)
        return sc


def sha(path):
    with open(path, "rb") as handle:
        return hashlib.sha256(handle.read()).hexdigest()


def main():
    os.makedirs(os.path.join(OUT, "figs"), exist_ok=True)
    b = JPBuilder()
    b.write_all = True
    b.selected = set()
    rows = []
    for sid in SITES:
        sc = b.site(sid)
        digest = sha(os.path.join(OUT, f"{sid}.yaml"))
        for p in sc["configs"]:
            rows.append(dict(config_id=f"{sid}__gap_s={p['gap_s']:g}", set="jp_v33", scenario_id=sid,
                             family="JP", params_json=json.dumps(p, sort_keys=True),
                             scenario_sha256=digest))
    order = list(range(len(rows)))
    random.Random(ORDER_SEED).shuffle(order)
    for pos, i in enumerate(order):
        rows[i]["order"] = pos
    rows.sort(key=lambda r: r["order"])
    path = os.path.join(CFG, "jp_v33_v1.csv")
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
