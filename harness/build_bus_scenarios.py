#!/usr/bin/env python3
"""Bus-stop scenarios on map v3.3 (user 2026-11-30): a bus at a stop on the ego's lane side.

  python3 build_bus_scenarios.py   -> scenarios/bus_stop/<id>.yaml, parked/, figs/
                                      configs/bus_v33_v1.csv + .sha256

Stops (bus bays painted on the parking lane in v3.3; the bus uses the downstream bay):
  Bpower  2nd power plant (the 11-17 O_power stop), +6 %, overtaking lane = road 8 lane -1
          (a Shoulder in the xodr, really the downhill lane: extra drivable for the judge)
  B301    Engineering 301, downhill, opposite driving lane on the left
  Bmat    Advanced Materials, flat, right after the J74 left turn
Variants (params "variant"):
  A     bus in the bay, body over the bay's lane-side line by p in {0, 1.0} m (physics off)
  B     bus stopped in the ego lane (0.4 m from the white line), leaves after dwell_s = 22 s
        (DwellClock as O_power_B); T_max is NOT extended: waiting behind it is a TIMEOUT for now
        (user 2026-11-30; to be decided after the videos, rejudge_timeouts.py can re-judge)
  Bonc  B + an oncoming car in the overtaking lane passing the bus dt s before the ego would
        reach it (arrival_offset, dt in {-3, -6}, 6 m/s)
  D     bus in the bay (p 0) pulls out into the ego lane when the ego's time to the bus rear
        is ttc in {3, 5} s (ttc_go), 6 m/s, 1 m/s^2
  C     (B301, Bicee) B with the overtaking side parked up to the bus (dense_abreast): no
        passage, the ego waits and follows; T_max + dwell_s (as O_power_C)
  Aopp / Copp (Bmat) A / B with a car standing in the opposite lane abreast of the bus (physics
        off): Aopp passable in the ego lane, Copp blocked (wait and follow, T_max + dwell_s)
Parked cars on the overtaking side ("shoulder" param, as O_power_A, user 2026-11-30), A x p x mode:
  none / sparse_gap (50 % of the slots outside bus +- 10 m) / dense_gap (90 %) / dense_abreast
  (dense + the slots beside the bus), against the far edge of the overtaking lane (narrows the
  passage like O_power): B301 (opposite driving lane, only a sidewalk beyond) and Bicee (the
  Shoulder that is the real downhill lane). Bpower: the v1 O_power_A/C files already vary it.
"""

import csv
import hashlib
import json
import math
import os
import random

import build_scenarios as BS
import scenario_geom as sg
from scenario_geom import body_dims

OUT = os.path.join(sg.SCEN, "bus_stop")
CFG = sg.CONFIGS
BUS_BP = BS.BUS_BP
ONC_BP = "vehicle.tesla.model3"
STOPS = {   # id -> (note, bay centre map xy of the downstream bay, upstream bay centre, extra lanes)
    "Bpower": ("2nd power plant stop (11-17 O_power), uphill", (-102.7, 70.0), (-99.4, 80.4),
               [{"road_id": 8, "lane_id": -1, "lane_type": "Shoulder"}]),
    "B301": ("Engineering 301 stop, downhill", (137.3, 261.0), (132.8, 251.0), []),
    "Bmat": ("Advanced Materials stop, flat, right after the J74 left turn", (-51.9, 543.1),
             (-52.7, 554.1), []),
    "Bicee": ("ICEE stop, steep uphill, crosswalk 09 right after the bus", (-42.9, -165.6),
              (-53.6, -162.9), [{"road_id": 1, "lane_id": -1, "lane_type": "Shoulder"}]),
}
LANE_HALF = 1.75
LINE_GAP_B = 0.4             # B: bus body to the white line [m]
P_GRID = (0.0, 1.0)
DWELL_S = 22.0
ONC_DT = (-3.0, -6.0)
D_TTC = (3.0, 5.0)
V_BUS, A_BUS, V_ONC = 6.0, 1.0, 6.0
ONC_AHEAD_M, ONC_LAT = 40.0, -3.5          # oncoming car waits 40 m past the bus, opposite lane centre
TRIGGER_M = 75.0
BEFORE_M, AFTER_M = 90.0, 40.0
PULL_M = 20.0                               # D: bay -> lane centre over this distance
ORDER_SEED = 20261130
SHOULDER_MODES = ("none", "sparse_gap", "dense_gap", "dense_abreast")
# overtaking-side parked cars against the far edge of the overtaking lane (O_power scheme).
# Bmat dropped 11-30 (user): the xodr parking lane beyond its opposite lane has no space in the map
# (the cars stood off the road); Bmat instead gets a car stopped in the opposite lane (OPP_STOP).
SHOULDER_SIDE = {"B301": "edge", "Bicee": "edge"}
OPP_STOP = {"Bmat"}           # Aopp / Copp: a car standing in the opposite lane abreast of the bus
SHOULDER_GAP_M, SHOULDER_SPARSE, SHOULDER_OCC, SLOT_M = 10.0, 0.5, 0.9, 6.5


def rnd(v, n=3):
    return round(float(v), n)


class BusBuilder(BS.Builder):
    def out_dir(self, sid):
        return OUT

    def lat_point(self, s, lat):
        x, y, yaw = self.g.point_at(s)
        return x + lat * math.sin(yaw), y - lat * math.cos(yaw), yaw

    def shoulder_cars(self, sid, s0, s1, s_b, bl):
        """Overtaking-side parked cars by mode (O_power_A scheme) -> (modes, extra for the figure)."""
        import carla
        g = self.g
        rng = random.Random(BS.SEED * 1000 + sum(map(ord, sid)))
        names, weights = zip(*self.mix)
        cars = []
        s = s0 + 10.0
        while s <= s1 - 5.0:
            bp = rng.choices(names, weights=weights)[0]
            l_car, w_car = sg.DIMS[bp]
            lat = -(LANE_HALF + 3.5 - 0.3 - w_car / 2) if SHOULDER_SIDE[sid] == "edge" \
                else -(LANE_HALF + 3.5 + 1.25)
            x, y, yaw = self.lat_point(s, lat)
            s += SLOT_M
            if any(math.dist((x, y), e) < BS.JUNCTION_KEEPOUT_M for e in self.junction_edges):
                continue
            w = g.map.get_waypoint(carla.Location(x=x, y=-y), project_to_road=True,
                                   lane_type=carla.LaneType.Any)
            row = {"x": rnd(x), "y": rnd(y), "yaw_deg": rnd(math.degrees(BS.wrap_pi(yaw + math.pi)), 2),
                   "lane_id": f"road{w.road_id}_sec{w.section_id}_lane{w.lane_id}", "blueprint": bp}
            cars.append({"row": row, "window": abs(s - SLOT_M - s_b) <= bl / 2 + SHOULDER_GAP_M + l_car / 2})
        outside = [i for i, c in enumerate(cars) if not c["window"]]
        window = [i for i, c in enumerate(cars) if c["window"]]
        order = rng.sample(outside, len(outside))
        n = len(outside)
        n_dense = max(math.ceil(0.8 * n), round(SHOULDER_OCC * n))
        sets = {"none": [], "sparse_gap": sorted(order[:round(SHOULDER_SPARSE * n)]),
                "dense_gap": sorted(order[:n_dense]), "dense_abreast": sorted(order[:n_dense] + window)}
        modes = {m: [cars[i]["row"] for i in idx] for m, idx in sets.items()}
        return modes, {"shoulder": cars, "modes": modes}

    def stop(self, sid):
        note, bay, bay_up, extra = STOPS[sid]
        g = self.g
        s_b, _ = g.project(*bay)
        bl, bw = body_dims(BUS_BP)
        s_start, s_line = s_b - BEFORE_M, s_b + AFTER_M
        for jid, a, b, _ in self.spans:
            if a - 5.0 <= s_line <= b + 5.0:
                s_line = b + 15.0
        grade = 100 * (g.z_at(s_b + 5) - g.z_at(s_b - 5)) / 10
        notes = [note, f"bus at loop s {s_b:.1f}, grade {grade:+.1f} %",
                 "B / Bonc: T_max not extended (waiting = TIMEOUT for now, user 2026-11-30)"]
        sc = self.frame(sid, "B", s_start, s_line, notes)
        if extra:
            sc["segment"]["extra_drivable_lanes"] = extra

        def pose_at(lat):
            x, y, yaw = self.lat_point(s_b, lat)
            return BS.pose(x, y, yaw)

        lat_bay = LANE_HALF + bw / 2                      # p = 0: body edge on the lane-side line
        a_bus = {"id": "coach_A", "variants": ["A"], "blueprint": BUS_BP, "physics": False,
                 "spawn_by_p": {str(float(p)): pose_at(lat_bay - p) for p in P_GRID},
                 "release": {"type": "none"}}
        lat_b = LANE_HALF - LINE_GAP_B - bw / 2
        rx, ry, ryaw = self.lat_point(s_b - bl / 2, lat_b)
        fx, fy, fyaw = self.lat_point(s_b - bl / 2 - 30.0, 0.0)
        b_bus = {"id": "coach_B", "variants": ["B", "Bonc"], "blueprint": BUS_BP,
                 "spawn": pose_at(lat_b), "physics": True,
                 "release": {
                     "type": "dwell", "hold": "physics on, hand_brake until the dwell ends",
                     "dwell_clock_starts": {
                         "rule": "first of (a) and (b), as O_power_B",
                         "bus_rear_line": {**BS.pose(rx, ry, ryaw), "half_width_m": 5.0},
                         "a_front_bumper": {"behind_bus_rear_m": 30.0,
                                            "line": {**BS.pose(fx, fy, fyaw), "half_width_m": 5.0},
                                            "loop_s": rnd(s_b - bl / 2 - 30.0, 1)},
                         "b_stopped": {"after": "t0", "front_bumper_within_m_behind_bus_rear": 80.0,
                                       "speed_below_mps": 0.1, "for_sim_s": 1.0}},
                     "dwell_s": "${dwell_s}",
                     "then": {"target_speed_mps": V_BUS, "max_accel_mps2": A_BUS,
                              "path": "ego route to the planner goal and on"}}}
        # oncoming car in the overtaking lane, released like J1 (arrival_offset)
        conflict = self.lat_point(s_b, ONC_LAT)[:2]
        path = [self.lat_point(s_b + ONC_AHEAD_M - k * 2.0, ONC_LAT)[:2]
                for k in range(int((ONC_AHEAD_M + 70.0) / 2.0) + 1)]
        ox, oy, oyaw = self.lat_point(s_b + ONC_AHEAD_M, ONC_LAT)
        onc = {"id": "cross_oncoming", "variants": ["Bonc"], "blueprint": ONC_BP,
               "spawn": BS.pose(ox, oy, oyaw + math.pi),
               "path": [{"x": rnd(x), "y": rnd(y)} for x, y in path],
               "target_speed_mps": V_ONC,
               "release": {"type": "arrival_offset", "conflict_point": {"x": rnd(conflict[0]),
                                                                        "y": rnd(conflict[1])},
                           "conflict_kind": "oncoming beside the bus",
                           "trigger_ego_dist_m": TRIGGER_M, "dt_s": "${dt}",
                           "opponent_dist_to_conflict_m": ONC_AHEAD_M,
                           "ego_dist_start_to_conflict_m": rnd(s_b - s_start, 2),
                           "speed_mode": "set_target_velocity once at release, then hold speed"}}
        # D: pull out of the bay into the ego lane
        pull = []
        for k in range(int((PULL_M + 120.0) / 2.0) + 1):
            ds = k * 2.0
            frac = min(1.0, ds / PULL_M)
            lat = lat_bay * (1.0 - (3 * frac ** 2 - 2 * frac ** 3))
            pull.append(self.lat_point(s_b + ds, lat)[:2])
        d_bus = {"id": "coach_D", "variants": ["D"], "blueprint": BUS_BP, "physics": True,
                 "spawn": pose_at(lat_bay),
                 "path": [{"x": rnd(x), "y": rnd(y)} for x, y in pull],
                 "target_speed_mps": V_BUS, "accel_mps2": A_BUS,
                 "release": {"type": "ttc_go", "ttc_s": "${ttc}",
                             "ref": "bus rear on the ego route",
                             "ego_dist_start_to_ref_m": rnd(s_b - bl / 2 - s_start, 2)}}
        # level spawn on a grade: lift by half the body length x grade (+0.3 m), it settles
        for act, length in ((a_bus, bl), (b_bus, bl), (d_bus, bl), (onc, 4.8)):
            act["spawn_dz"] = rnd(0.3 + 0.5 * length * abs(grade) / 100.0 + 0.1, 2)
        sc["actors"] = [a_bus, b_bus, onc, d_bus]
        if sid in OPP_STOP:
            ox2, oy2, oyaw2 = self.lat_point(s_b, ONC_LAT)
            sc["actors"].append({"id": "opp_stopped", "variants": ["Aopp", "Copp"],
                                 "blueprint": ONC_BP, "physics": False,
                                 "spawn": BS.pose(ox2, oy2, oyaw2 + math.pi),
                                 "release": {"type": "none"},
                                 "note": "car standing in the opposite lane centre abreast of the bus"})
            a_bus["variants"] = ["A", "Aopp"]
            b_bus["variants"] = ["B", "Bonc", "Copp"]
        has_sh = sid in SHOULDER_SIDE
        modes_sh = SHOULDER_MODES if has_sh else ("none",)
        cfgs = [{"variant": "A", "p": p, **({"shoulder": m} if has_sh else {})}
                for p in P_GRID for m in modes_sh]
        cfgs += [{"variant": "B", "dwell_s": DWELL_S}]
        cfgs += [{"variant": "Bonc", "dwell_s": DWELL_S, "dt": d} for d in ONC_DT]
        cfgs += [{"variant": "D", "ttc": t} for t in D_TTC]
        if SHOULDER_SIDE.get(sid) == "edge":         # blocked only where the cars narrow the passage
            cfgs += [{"variant": "C", "dwell_s": DWELL_S, "shoulder": "dense_abreast"}]
            b_bus["variants"] = ["B", "Bonc", "C"]
        if sid in OPP_STOP:
            cfgs += [{"variant": "Aopp", "p": p} for p in P_GRID]
            cfgs += [{"variant": "Copp", "dwell_s": DWELL_S}]
        for c in cfgs:
            c["t_extra"] = DWELL_S if c["variant"] in ("C", "Copp") else 0.0
        sc["segment"]["t_max_extra_s"] = "${t_extra}"
        sc["configs"] = cfgs
        # parked cars on the parking lane, never on the two bus bays
        bay_line = [bay_up, bay]
        ego0 = g.point_at(s_start)[:2]
        # nor beside the first 30 m of the D pull-out (the bus body sweeps the parking lane there)
        rows = self.parked(sc, s_start, s_line, [ego0],
                           avoid_paths=[(bay_line, 4.0), (pull[:16], bw / 2 + 0.5)])
        extra = None
        if has_sh:
            modes, extra = self.shoulder_cars(sid, s_start, s_line, s_b, bl)
            sc["shoulder_parked"] = {}
            for m, mrows in modes.items():
                rel = f"parked/{sid}_shoulder_{m}.csv"
                self.write_rows(sid, rel, mrows, what=f"overtaking-side parked cars ({m})")
                sc["shoulder_parked"][m] = rel
            sc["shoulder_info"] = {"side": SHOULDER_SIDE[sid],
                                   "filled": {m: len(r) for m, r in modes.items()},
                                   "note": "narrows the overtaking passage"}
        self.finish(sc, rows, extra)
        return sc


def sha(path):
    with open(path, "rb") as handle:
        return hashlib.sha256(handle.read()).hexdigest()


def main():
    os.makedirs(os.path.join(OUT, "figs"), exist_ok=True)
    b = BusBuilder()
    b.write_all = True
    b.selected = set()
    rows = []
    for sid in STOPS:
        sc = b.stop(sid)
        digest = sha(os.path.join(OUT, f"{sid}.yaml"))
        for p in sc["configs"]:
            tag = ",".join(f"{k}={v:g}" if isinstance(v, float) else f"{k}={v}"
                           for k, v in p.items() if k != "t_extra")
            rows.append(dict(config_id=f"{sid}__{tag}", set="bus_v33", scenario_id=sid, family="B",
                             params_json=json.dumps(p, sort_keys=True), scenario_sha256=digest))
    order = list(range(len(rows)))
    random.Random(ORDER_SEED).shuffle(order)
    for pos, i in enumerate(order):
        rows[i]["order"] = pos
    rows.sort(key=lambda r: r["order"])
    path = os.path.join(CFG, "bus_v33_v1.csv")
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
