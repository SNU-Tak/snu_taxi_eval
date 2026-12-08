#!/usr/bin/env python3
"""Showcase scenes (user 2026-12-06): busier situations for the final presentation. Not in the v2
statistics; one fixed configuration each.

  python3 build_showcase.py  -> scenarios/showcase/SH1.yaml, SH2.yaml (+ parked/, routes/, figs/),
                                configs/showcase_v1.csv

SH1 busy street (loop s 120-520, road 3 to J17): the W200 jaywalker group (3), the P03 crosswalk group
    (3), JP17 (3 oncoming cars then a walker at crosswalk 04), plus four oncoming cars at 6 m/s, two
    cars ahead of the ego at 5 m/s, three more walkers crossing mid-block and three on the sidewalk.
    The added cars stop for walkers in front of them (maneuver yield_walkers); they never react to
    the ego.
SH2 U-turn (loop s 185-420, road 3): an oncoming car turns across the ego lane ahead of the ego in
    three moves (forward left into the ego lane up to the parking lane, reverse, forward into the
    ego lane ahead of the ego) and drives off in the ego's direction; two more oncoming cars.

Built with build_challenge_v1.main (segment mode); hand-built actors use the director maneuver kind.
"""

import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import build_challenge_v1 as C1                            # noqa: E402
import scenario_geom as sg                                 # noqa: E402

OUT = os.path.join(sg.SCEN, "showcase")
CAR = "vehicle.tesla.model3"
CARS = ["vehicle.tesla.model3", "vehicle.audi.a2", "vehicle.toyota.prius", "vehicle.nissan.micra",
        "vehicle.mini.cooper_s", "vehicle.lincoln.mkz_2020"]
W_LANE = 3.5
V_OPP = 3.5                     # opposite lane centre, left of the ego lane centre
# 12-07 user: more of the custom students, no children (0009-0014 are children; one was hit by a car ahead)
WALKERS = ["walker.pedestrian.student_backpack", "walker.pedestrian.student_crossbody",
           "walker.pedestrian.student_varsity_navy", "walker.pedestrian.student_varsity_burgundy",
           "walker.pedestrian.0002", "walker.pedestrian.0016", "walker.pedestrian.0018", "walker.pedestrian.0020",
           "walker.pedestrian.0026", "walker.pedestrian.0041"]
BUSES = ["vehicle.snu.bus_5511", "vehicle.snu.bus_5516", "vehicle.snu.bus_gwanak02", "vehicle.snu.bus_5513"]
PROFILES = {"walk": {"type": "walk"}}


def rnd(v, n=3):
    return round(float(v), n)


def at(g, s, v):
    """Map point at loop s, v m left of the loop lane centre."""
    x, y, yaw = g.point_at(s)
    return rnd(x - math.sin(yaw) * v), rnd(y + math.cos(yaw) * v)


def yaw_at(g, s, back=False):
    return rnd(math.degrees(g.point_at(s)[2]) + (180.0 if back else 0.0), 2)


def uv(g, s_ref, u, v):
    return at(g, s_ref + u, v)


def pts(seq):
    return [{"x": x, "y": y} for x, y in seq]


def car(aid, bp, spawn, legs, s_ref_rel, initial_speed=True, yield_walkers=True, accel=1.5):
    return {"id": aid, "blueprint": bp, "spawn": spawn, "physics": True, "accel_mps2": accel,
            "yield_walkers": yield_walkers, "yield_ahead_m": 12.0, "yield_half_w": 2.4,   # 12-07: longer box
            "release": {"type": "maneuver", "ego_dist_start_to_ref_m": rnd(s_ref_rel, 2),
                        "initial_speed": initial_speed},
            "legs": legs}


def oncoming(g, aid, bp, s_from, s_to, s0, v=6.0, release_rel=0.5):
    path = [at(g, s, V_OPP) for s in frange(s_from, s_to, -2.0)]
    x, y = path[0]
    return car(aid, bp, {"x": x, "y": y, "yaw_deg": yaw_at(g, s_from, back=True)},
               [{"path": pts(path), "speed_mps": v, "max_s": 150.0}], release_rel)


def ahead(g, aid, bp, s_from, s_park, v=5.0, release_rel=0.5):
    """A car ahead of the ego in its lane that pulls into the parking lane at s_park and stays there
    (through J17 the stopped cars made the ego evade into road 5, 12-06)."""
    path = [at(g, s, 0.0) for s in frange(s_from, s_park - 16.0, 2.0)]
    path += [at(g, s, -3.0 * (1 - math.cos(math.pi * (s - s_park + 16.0) / 16.0)) / 2)
             for s in frange(s_park - 14.0, s_park, 2.0)]
    x, y = path[0]
    return car(aid, bp, {"x": x, "y": y, "yaw_deg": yaw_at(g, s_from)},
               [{"path": pts(path), "speed_mps": v, "max_s": 150.0, "end_tol_m": 2.0, "hold_s": 900.0}],
               release_rel)


def frange(a, b, step):
    out, s = [], a
    while (s <= b + 1e-9) if step > 0 else (s >= b - 1e-9):
        out.append(s)
        s += step
    return out


def walker(g, aid, k, s_c, s0, side, ttc, v=1.3, wait_far=False):
    """A walker crossing the road at loop s s_c from the right (side -1) or left (+1) kerb."""
    # 12-08: a crosser that stopped on the far sidewalk 0.8 m past the kerb stood on the stroller line,
    # was walked into and flung 16 m -> far end 1.6 m past the kerb (strollers walk at 0.6 m)
    v_kerb_r = -(W_LANE / 2 + 2.5 + 0.8)
    v_kerb_l = V_OPP + W_LANE / 2 + (0.8 if side > 0 else 1.6)
    a, b_ = (v_kerb_r, v_kerb_l) if side < 0 else (v_kerb_l, v_kerb_r)
    edge = -W_LANE / 2 if side < 0 else W_LANE / 2
    seq = [at(g, s_c, a), at(g, s_c, edge), at(g, s_c, 0.0), at(g, s_c, b_)]
    d_enter = math.dist(seq[0], seq[1])
    sx, sy = seq[0]
    heading = math.degrees(math.atan2(seq[-1][1] - sy, seq[-1][0] - sx))
    return {"id": aid, "blueprint": WALKERS[k % len(WALKERS)],
            "spawn": {"x": sx, "y": sy, "yaw_deg": rnd(heading, 2)}, "path": pts(seq),
            "target_speed_mps": v,
            "release": {"type": "pedestrian", "mode": "cross", "spawn_mode": "at_release",
                        "ttc_s": ttc, "start_latency_s": 0.3, "lane_entry_index": 1,
                        "lane_entry_dist_m": rnd(d_enter, 2), "profile": "walk", "profiles": PROFILES,
                        "timing": "entry", "conflict_point": {"x": seq[2][0], "y": seq[2][1]},
                        "ego_dist_start_to_conflict_m": rnd(s_c - s0, 2)}}


def stroller(g, aid, k, s_a, s_b, s0, side):
    """A walker along the sidewalk (never enters the road)."""
    # right side 12-07: 1.2 m past the kerb walked into an obstacle (X_side0 stuck for 100 s) -> 0.6 m
    # left side 12-08: two lines on the 2 m sidewalk by direction (towards the ego 0.7 m, away 1.6 m
    # past the kerb): walkers on one line met head-on and one was flung into the road
    vv = -(W_LANE / 2 + 2.5 + 0.6) if side < 0 else V_OPP + W_LANE / 2 + (0.6 if s_b < s_a else 1.6)
    seq = [at(g, s, vv) for s in frange(s_a, s_b, 4.0 if s_b > s_a else -4.0)]
    sx, sy = seq[0]
    heading = math.degrees(math.atan2(seq[1][1] - sy, seq[1][0] - sx))
    return {"id": aid, "blueprint": WALKERS[k % len(WALKERS)], "sidewalk": True,   # cars don't yield to it
            "spawn": {"x": sx, "y": sy, "yaw_deg": rnd(heading, 2)}, "path": pts(seq),
            "target_speed_mps": 1.2,
            "release": {"type": "pedestrian", "mode": "cross", "spawn_mode": "pre", "ttc_s": 60.0,
                        "start_latency_s": 0.0, "lane_entry_index": len(seq) - 1,
                        "lane_entry_dist_m": 1000.0, "profile": "walk", "profiles": PROFILES,
                        "timing": "entry", "conflict_point": {"x": seq[-1][0], "y": seq[-1][1]},
                        "ego_dist_start_to_conflict_m": rnd(max(s_a, s_b) - s0 + 30.0, 2)}}


def sh1_extra(b, g, wrap, s0):
    actors = []
    # oncoming flow on road 3; 12-07 user: mostly buses
    for k, s in enumerate((270.0, 300.0, 341.0, 368.0, 400.0, 430.0)):
        bp = BUSES[(k // 2 + k) % len(BUSES)] if k in (0, 1, 3, 4) else CARS[k % len(CARS)]
        actors.append(oncoming(g, f"X_onc{k}", bp, s, 150.0, s0))
        if "bus" in bp:
            actors[-1]["spawn_dz"] = 1.0   # 12 m body level on the ~11 % grade (X_onc3 failed at 0.3 m)
    # two cars just ahead, a little slower than the ego's 20 km/h cruise: the ego follows them, and
    # they stop for walkers in front of them
    # 12-08: start past the W200 jaywalkers (s 200; from s0 + 14 the ego followed them into the group)
    # and released when the ego nears the group
    actors.append(ahead(g, "X_ahead0", CARS[4], 222.0, 418.0, v=4.2, release_rel=170.0 - s0))
    actors.append(ahead(g, "X_ahead1", CARS[5], 236.0, 432.0, v=4.2, release_rel=170.0 - s0))
    # mid-block crossers; 12-07: the one at s 345 was hit by a JP17 oncoming car -> s 282;
    # 12-08: s 262 stood at an obstacle on the kerb -> 256
    # 12-08: the two from the left (s 268, 292) crossed the oncoming flow first; behind a yielding
    # oncoming car one stepped out in front of the ego -> right-side crossers only
    # 12-08 b: the far (left) sidewalk has a tree every ~9.4 m (s ~246, 256, 265, 274, 283, 293, 303,
    # 312, 324, 335); crossers that ended at a tree stopped short on the stroller line -> between trees
    for k, (s_c, side, ttc) in enumerate(((251.0, -1, 5.0), (318.0, -1, 4.0), (278.0, -1, 7.0))):
        actors.append(walker(g, f"X_ped{k}", (0, 2, 4)[k], s_c, s0, side, ttc))
    # sidewalk walkers (12-07 user: more of them, students first). 12-08: all on the left sidewalk,
    # one line 0.6 m past the kerb, all towards the ego, 65 m each with staggered starts: same speed,
    # so nobody overtakes or meets anyone head-on (head-on pairs collided and one was flung into the
    # road); the right sidewalk one crossed the crossers' start points 0.2 m apart
    # 12-08 b: the sidewalk trees at s 237-266 (crowns ~2.2 m from the trunk at head height) and a
    # terrain bump at s ~334 stopped walkers on this line (one stood 12 s, was pushed into the road by
    # the next) -> walk only between s 332 and 270, 32 m each, 6 m apart
    for k, s_a in enumerate((332.0, 326.0, 320.0, 314.0, 308.0, 302.0)):
        actors.append(stroller(g, f"X_side{k}", (5, 1, 4, 2, 3, 0)[k], s_a, s_a - 32.0, s0, +1))
    for a in actors:
        a["challenge_event"] = "X"
        a["retire"] = {"span_end_s": 600.0}
    return actors, [{"tag": "X", "scenario": "hand-built", "params": {}, "event_s": 300.0,
                     "segment": [s0, s0 + 0.1],   # parking: keep the LOOP list along the street
                     "desc": "6 oncoming (4 buses), 2 cars ahead, 3 mid-block crossers, 6 on the sidewalk"}]


S_U = 340.0          # SH2 U-turn point (loop s)


def sh2_extra(b, g, wrap, s0):
    # three-point turn in the road frame (u along the ego direction from S_U, v left of the ego lane
    # centre): forward left arc from the opposite lane to across the ego lane (nose in the cleared
    # parking lane), straight back towards the opposite lane (no motion towards the ego: the sampling
    # planner stands close behind it, 12-06 try4), forward left arc through the cleared parking lane
    # into the ego lane, heading +u
    U0, R0, R2 = 18.0, 4.5, 4.5
    c0 = (U0, V_OPP - R0)
    arc0 = [(c0[0] + R0 * math.cos(math.radians(t)), c0[1] + R0 * math.sin(math.radians(t)))
            for t in range(90, 181, 10)]
    e0 = arc0[-1]                                    # heading -v here
    back = [(e0[0], e0[1] + d) for d in frange(0.5, 3.5, 0.5)]
    e1 = back[-1]
    c2 = (e1[0] + R2, e1[1])
    arc2 = [(c2[0] + R2 * math.cos(math.radians(t)), c2[1] + R2 * math.sin(math.radians(t)))
            for t in range(180, 271, 10)]
    v_end = arc2[-1][1]
    leg2 = arc2 + [(arc2[-1][0] + d, v_end * (1 + math.cos(math.pi * min(1.0, d / 14.0))) / 2)
                   for d in frange(2.0, 14.0, 2.0)] + [(u, 0.0) for u in frange(arc2[-1][0] + 17.0, 140.0, 3.0)]
    straight = [(u, V_OPP) for u in frange(65.0, U0 + 2.0, -2.0)]
    arc1 = back

    def m(seq):
        return pts([uv(g, S_U, u, v) for u, v in seq])

    sx, sy = uv(g, S_U, *straight[0])
    turner = car("U_turn", "vehicle.audi.a2", {"x": sx, "y": sy, "yaw_deg": yaw_at(g, S_U + 65.0, back=True)},
                 [{"path": m(straight), "speed_mps": 6.0},
                  {"path": m(arc0), "speed_mps": 2.0, "lookahead_m": 2.5, "end_tol_m": 1.5, "hold_s": 2.0,
                   "max_s": 15.0},
                  # 12-07 user: more back and forth. 12-08: back 1.5, forward 1.0, back 2.5 (net 3 m as
                  # before) so the ego lane stays blocked until the last reverse (a 3 m first reverse
                  # opened a gap the sampling ego crept into)
                  {"path": m(arc1), "speed_mps": 1.0, "reverse": True, "dist_m": 1.5, "fixed_steer": 0.0,
                   "hold_s": 1.5, "max_s": 6.0, "wait_ego_m": 15.0},
                  {"path": m(arc1[::-1]), "speed_mps": 1.0, "dist_m": 1.0, "fixed_steer": 0.0,
                   "hold_s": 1.5, "max_s": 6.0, "wait_ego_m": 15.0},
                  {"path": m(arc1), "speed_mps": 1.2, "reverse": True, "dist_m": 2.5, "fixed_steer": 0.0,
                   "hold_s": 1.0, "max_s": 8.0, "wait_ego_m": 15.0},
                  {"path": m(leg2), "speed_mps": 4.0, "lookahead_m": 3.0, "max_s": 60.0, "wait_ego_m": 15.0}],
                 S_U - 115.0 - s0, yield_walkers=False)   # 12-07 user: later (S_U - 135 turned with the ego ~100 m away)
    actors = [turner,
              oncoming(g, "U_onc0", CARS[2], S_U + 10.0, 140.0, s0, release_rel=0.5)]
    # (a second oncoming car from S_U + 110 caught up with the turner still waiting at its spawn, 12-06)
    for a in actors:
        a["challenge_event"] = "U"
        a["retire"] = {"span_end_s": 420.0}
    return actors, [{"tag": "U", "scenario": "hand-built", "params": {}, "event_s": S_U,
                     "segment": [S_U - 1.0, S_U + 1.0],
                     "desc": "oncoming car makes a three-point U-turn across the ego lane ahead of the ego"}]


SH1_EVENTS = [
    ("W", "pedestrian", "W200g", {"variant": "group", "ped_mode": "cross", "profile": "walk",
                                  "timing": "entry", "ttc": 2.5, "t_extra": 0.0}),
    ("P", "pedestrian", "P03g", {"variant": "group", "ped_mode": "cross", "profile": "walk",
                                 "timing": "entry", "ttc": 4.5, "t_extra": 0.0}),   # 12-08: 3.0 sent the last one in front of a creeping ego
    ("J", "junction_pedestrian", "JP17", {"dt_0": -17.0, "dt_1": -15.0, "dt_2": -13.0, "gap_s": 9.0,   # 12-08: was -13/-11/-9 (met the P03 walkers)
                                          "profile": "walk", "timing": "entry"}),
]
SH1_DESC = {"W": "W200 jaywalker group (3) between parked cars", "P": "P03 crosswalk group (3)",
            "J": "JP17: 3 oncoming cars, then a walker at crosswalk 04"}


def retime_sh1(path):
    """12-08: SH1 only. The P03 group (ttc 2.0-2.4 s, 5 s stand in the lane) met the JP17 oncoming
    cars and, released while the ego crept behind the ahead cars, the ego: cross 7 s ahead without
    standing and after the last JP17 car, which comes 7 s earlier (they pass the P03 crosswalk ~6 s
    after their own conflict point)."""
    import yaml
    head = [ln for ln in open(path).read().splitlines(True) if ln.startswith("#")]
    sc = yaml.safe_load(open(path))
    for a in sc["actors"]:
        r = a["release"]
        if a["id"].startswith("P_ped"):
            r["ttc_s"] = round(float(r["ttc_s"]) + 5.0, 2)
            r["stop_s"] = 0.0
            # and only once the last JP17 car is past the P03 crosswalk (it passes ~(167, 363))
            r.update({"after_actor": "J_cross_onc2", "after_point": {"x": 167.2, "y": 363.6},
                      "after_clear_m": 8.0, "after_and_ego": True})
        elif a["id"].startswith("J_cross_onc"):
            r["dt_s"] = float(r["dt_s"]) - 7.0
            r["trigger_ego_dist_m"] = 200.0
            a["retire"]["behind_m"] = 40.0
    with open(path, "w") as h:
        h.writelines(head)
        yaml.safe_dump(sc, h, sort_keys=False, allow_unicode=True, width=110)


def write_cfg():
    import csv
    import hashlib
    import json
    rows = []
    for k, sid in enumerate(("SH1", "SH2")):
        path = os.path.join(OUT, f"{sid}.yaml")
        rows.append(dict(config_id=f"{sid}__challenge", set="showcase", order=k, scenario_id=sid,
                         family="SH", params_json=json.dumps({"variant": "challenge"}),
                         scenario_sha256=hashlib.sha256(open(path, "rb").read()).hexdigest(),
                         repeats=1, check_only=False))
    cfg = os.path.join(sg.CONFIGS, "showcase_v1.csv")
    with open(cfg, "w", newline="") as h:
        w = csv.DictWriter(h, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    os.remove(os.path.join(sg.CONFIGS, "_showcase_tmp.csv"))
    os.remove(os.path.join(sg.CONFIGS, "_showcase_tmp.csv.sha256"))


if __name__ == "__main__":
    common = dict(cfg_name="_showcase_tmp.csv", builder="build_showcase.py", date="2026-12-07", out=OUT,
                  set_name="showcase", family="SH")
    g = C1.BG.GeneralBuilder().g
    # crossing points and the U-turn swing: no parked car there (walkers cross the parking lane)
    sh1_clear = [(*at(g, s, v), 4.0) for s in (251.0, 278.0, 318.0) for v in (-3.0, V_OPP + 3.0)]
    sh1_clear += [(*at(g, s, -3.0), 6.0) for s in (410.0, 420.0, 430.0)]     # where the cars ahead park
    sh1_clear += [(172.5, 359.3, 3.0)]   # 12-07: the P03 walkers' path end (they walked into this car and fell)
    C1.main(sid="SH1", events_in=SH1_EVENTS, desc=SH1_DESC, segment=(120.0, 520.0), extra=sh1_extra,
            keep_clear=sh1_clear, **common)
    retime_sh1(os.path.join(OUT, "SH1.yaml"))
    C1.main(sid="SH2", events_in=[], desc={}, segment=(185.0, 420.0), extra=sh2_extra,
            keep_clear=[(*at(g, S_U + 18.0, -3.0), 16.0)], **common)
    write_cfg()
