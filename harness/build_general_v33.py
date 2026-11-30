#!/usr/bin/env python3
"""Straight / slope driving set on map v3.3 (user 2026-11-30), from the v1 general set (G).

  python3 build_general_v33.py   -> scenarios/straight/<id>.yaml, parked/, routes/, figs/
                                    configs/straight_v33_v2.csv + .sha256 (v1: D1 0.3 / 0.6)

Segments: the v1 G2, G4-G8 plus G0 (loop s 8-150, through the -25 % stretch at the 302 stop).
G8 (ICEE, +19 %) is a regular segment now (the steep grades were benched on 11-30 and the
actuation grade gain 0.78 applied). Every segment has a lane to the left for overtaking
(opposite driving lane, or a Shoulder that is the real other-direction lane).
Variants (judged in general mode as v1):
  base   parked cars only
  D1     oncoming car over the centre line, invade 0.3 / 0.5 m (two-way segments; 0.6 until 12-01)
  D2     lead car brakes at 2 / 4 m/s^2 to a stop, waits 3 s, goes again
  D3     lead car brakes at 2 m/s^2 to a stop and stays (120 s): the ego has to overtake
  D4     lead car at 5 km/h (1.39 m/s) for the whole segment: the ego has to overtake
The v1 D3 (a parked "blocker" for viewing) is dropped.
"""

import csv
import hashlib
import json
import os
import random

import build_general as BG
import scenario_geom as sg

BG.OUT = os.path.join(sg.SCEN, "straight")
BG.SEGMENTS = {"G0": (8.0, 150.0), **BG.SEGMENTS}
BG.CHECK_ONLY = {}
# D1 invasion 0.3 / 0.5 m (user 2026-12-01: was 0.6; a car that only follows its path sits diagonally
# across the centre line, 0.6 m was overdone)
BG.INVADE_M = (0.3, 0.5)
CFG = sg.CONFIGS
V_SLOW = 1.39            # 5 km/h
LONG_STOP_S = 120.0
ORDER_SEED = 20261130


class StraightBuilder(BG.GeneralBuilder):
    def out_dir(self, sid):
        return BG.OUT

    def finish(self, sc, rows, extra=None):
        if sc["id"] != "LOOP":
            lead = next(a for a in sc["actors"] if a["id"] == "lead1")
            lead["release"]["start_after_s"] = 0.5
            sc["actors"] = [a for a in sc["actors"] if a["id"] != "blocker1"]
            long_ = json.loads(json.dumps(lead))
            long_.update(id="lead_long", variants=["D3"])
            long_["brake"].update(decel_mps2=2.0, stop_s=LONG_STOP_S)
            slow = json.loads(json.dumps(lead))
            slow.update(id="lead_slow", variants=["D4"], target_speed_mps=V_SLOW, accel_mps2=1.0)
            slow["brake"].update(at_center_loop_s=round(sc["segment"]["loop_s"]["end_line"] + 1000.0, 1),
                                 decel_mps2=1.0, stop_s=0.0, then_target_speed_mps=V_SLOW)
            sc["actors"] += [long_, slow]
            sc["variants"] = [v for v in sc["variants"] if v != "D3"] + ["D3", "D4"]
            sc["variant_grid"]["D3"] = {}
            sc["variant_grid"]["D4"] = {}
            sc["repeats_by_variant"].update(D3=1, D4=1)
            sc["notes"].append(f"D3: lead stops at the segment middle and stays {LONG_STOP_S:g} s; "
                               f"D4: lead at {V_SLOW} m/s (5 km/h); both need an overtake")
        super().finish(sc, rows, extra)


def sha(path):
    with open(path, "rb") as handle:
        return hashlib.sha256(handle.read()).hexdigest()


def main():
    os.makedirs(os.path.join(BG.OUT, "figs"), exist_ok=True)
    b = StraightBuilder()
    b.write_all = True
    b.selected = set()
    for gid in BG.SEGMENTS:
        b.segment(gid)
    s_e1, _ = b.g.project(110.829, -19.024)
    b.loop(s_e1)
    import yaml
    rows = []
    for gid in list(BG.SEGMENTS) + ["LOOP"]:
        path = os.path.join(BG.OUT, f"{gid}.yaml")
        sc = yaml.safe_load(open(path))
        digest = sha(path)
        for variant in sc["variants"]:
            grid = sc["variant_grid"].get(variant) or {}
            key, values = next(iter(grid.items())) if grid else (None, [None])
            for v in values:
                params = {"variant": variant, **({key: v} if key else {})}
                tag = variant + (f"__{key}={v:g}" if key else "")
                rows.append(dict(config_id=f"{gid}__{tag}", set="straight_v33", scenario_id=gid,
                                 family="G", params_json=json.dumps(params, sort_keys=True),
                                 scenario_sha256=digest, repeats=1, check_only=False))
    order = list(range(len(rows)))
    random.Random(ORDER_SEED).shuffle(order)
    for pos, i in enumerate(order):
        rows[i]["order"] = pos
    rows.sort(key=lambda r: r["order"])
    out = os.path.join(CFG, "straight_v33_v2.csv")
    with open(out, "w", newline="") as handle:
        w = csv.DictWriter(handle, fieldnames=("config_id", "set", "order", "scenario_id", "family",
                                               "params_json", "scenario_sha256", "repeats",
                                               "check_only"))
        w.writeheader()
        w.writerows(rows)
    with open(out + ".sha256", "w") as handle:
        handle.write(f"{sha(out)}  {os.path.basename(out)}\n")
    print(f"{out}: {len(rows)} configs")


if __name__ == "__main__":
    main()
