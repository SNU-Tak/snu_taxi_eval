#!/usr/bin/env python3
"""One map of the whole final set: every scenario segment on the loop, coloured by category (no CARLA server).

  python3 harness/draw_overview_all.py [--out figs/overview_all.png]

Reads the final config lists named in harness/run_all.sh and each scenario's segment (loop s from the start to
the judge line); the LOOP demo lap is left out. Background (lanes, main loop, bus stops, crosswalks, the loop
junctions) is overview_common.base_map().
"""
import argparse
import collections
import csv
import os
import re

import yaml

import overview_common as oc

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
STYLE = {  # set -> (label, colour, lateral offset of the drawn segment [m])
    "straight": ("Straight / slope", "#2ca02c", 0.0),
    "junction": ("Junction", "#e6a000", 3.5),
    "pedestrian": ("Pedestrian", "#1f77b4", -3.5),
    "junction_pedestrian": ("Junction + pedestrian", "#9467bd", 6.5),
    "bus_stop": ("Bus stop", "#d62728", -6.5),
}


def set_configs():
    text = open(os.path.join(HERE, "run_all.sh")).read()
    return {m.group(1): m.group(2) for m in re.finditer(r'\[(\w+)\]="(\S+) \S+"', text)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(REPO, "figs", "overview_all.png"))
    args = ap.parse_args()
    fig, ax, geo, extent = oc.base_map(extra_right=10.0)
    counts = collections.Counter()
    for s, cfg in set_configs().items():
        rows = list(csv.DictReader(open(os.path.join(REPO, "configs", cfg + ".csv"))))
        rows = [r for r in rows if r["scenario_id"] != "LOOP"]
        counts[s] = len(rows)
        name, color, off = STYLE[s]
        for sid in sorted({r["scenario_id"] for r in rows}):
            seg = yaml.safe_load(open(os.path.join(REPO, "scenarios", s, sid + ".yaml")))["segment"]["loop_s"]
            oc.segment(ax, geo, float(seg["start"]), float(seg["end_line"]), color, off=off, lw=3.0)
        ax.plot([], [], color=color, lw=4, label=f"{name} ({counts[s]} configs)")
    total = sum(counts.values())
    oc.finish(fig, ax, extent, f"Final scenario set: {total} configs on the {geo.L / 1000:.2f} km loop "
              f"(+ LOOP demo lap)", args.out, legend_at=(0.42, 0.50))


if __name__ == "__main__":
    main()
