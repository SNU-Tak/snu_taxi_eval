#!/usr/bin/env python3
"""Overview of the straight / slope driving set (no CARLA server).

  python3 draw_overview_straight.py [--configs configs/straight_v33_v3.csv]
                                    [--out scenarios/straight/figs/overview_straight.png]

Per segment G0 .. G8: its loop stretch, the steepest grades on it and its variants (base parked
cars only, D1 oncoming car over the centre line, D2 lead brakes and goes again, D3 lead stops for
good, D4 lead at 5 km/h). LOOP (one whole lap) is named in the title.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os

import yaml

import overview_common as oc
import scenario_geom as sg

SCEN = os.path.join(sg.SCEN, "straight")
COLORS = {"G0": "#d62728", "G2": "#1f77b4", "G4": "#9467bd", "G5": "#ff7f0e", "G6": "#8c564b",
          "G7": "#2ca02c", "G8": "#e377c2"}
# label offset from the segment middle [m] (dx, dy)
OFFSET = {"G0": (95, 20), "G2": (110, -15), "G4": (20, 95), "G5": (110, 20), "G6": (95, 40),
          "G7": (80, 70), "G8": (150, 55)}


def variant_lines(rows):
    by = {}
    for r in rows:
        p = json.loads(r["params_json"])
        by.setdefault(p["variant"], []).append(p)
    out = []
    if "base" in by:
        out.append("base: parked cars only")
    if "D1" in by:
        out.append("D1 oncoming over the centre line " +
                   "/".join(f"{p['invade_m']:g}" for p in sorted(by["D1"], key=lambda p: p["invade_m"])) + " m")
    if "D2" in by:
        out.append("D2 lead brakes " + "/".join(f"{p['decel']:g}" for p in sorted(by["D2"], key=lambda p: p["decel"]))
                   + " m/s2, 3 s, goes")
    if "D3" in by:
        out.append("D3 lead stops for good (overtake)")
    if "D4" in by:
        out.append("D4 lead at 5 km/h (overtake)")
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--configs", default=os.path.join(sg.CONFIGS, "straight_v33_v3.csv"))
    ap.add_argument("--out", default=os.path.join(SCEN, "figs", "overview_straight.png"))
    a = ap.parse_args()
    cfg = list(csv.DictReader(open(a.configs)))
    fig, ax, geo, extent = oc.base_map()
    for sid, color in COLORS.items():
        if not any(r["scenario_id"] == sid for r in cfg):
            continue                 # G2: out of the set v3 (301 stop stretch, 12-02)
        sc = yaml.safe_load(open(os.path.join(SCEN, f"{sid}.yaml")))
        s0, s1 = sc["segment"]["loop_s"]["start"], sc["segment"]["loop_s"]["end_line"]
        pts = oc.segment(ax, geo, s0, s1, color)
        lo, hi = oc.grade_range(geo, s0, s1, window=20.0)
        rows = [r for r in cfg if r["scenario_id"] == sid]
        head = (f"{sid}: loop s {s0:g}-{s1:g}, {sc['segment']['length_m']:g} m\n"
                f"grade {lo:+.0f} .. {hi:+.0f} %, {len(rows)} configs")
        mx, my = pts[len(pts) // 2]
        dx, dy = OFFSET[sid]
        oc.label(ax, head + "\n" + "\n".join(variant_lines(rows)), (mx, my), (mx + dx, my + dy), color)
    n_loop = sum(1 for r in cfg if r["scenario_id"] == "LOOP")
    oc.finish(fig, ax, extent,
              "Straight / slope scenarios: map v3.3, ego cruise 20 km/h\n"
              f"{len(cfg)} configs (+ LOOP: one whole lap, parked cars only, {n_loop} config); "
              "judged in general mode; grade = steepest 20 m stretch", a.out, legend_at=(0.40, 0.38))


if __name__ == "__main__":
    main()
