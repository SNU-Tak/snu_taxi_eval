#!/usr/bin/env python3
"""Overview of the bus-stop scenario version (no CARLA server, 2026-11-30).

  python3 draw_overview_bus.py [--configs configs/bus_v33_v2.csv]
                               [--out scenarios/bus_stop/figs/overview_bus.png]

Map, counter-clockwise main loop, bus stops, and per bus-stop scenario its segment and a box with
the grade at the bus and its configs (A in the bay, B stopped in the lane, Bonc + oncoming car,
D pulling out).
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt                 # noqa: E402
import yaml                                     # noqa: E402
from matplotlib.patches import Polygon          # noqa: E402

import draw_scenario                            # noqa: E402
import scenario_geom as sg                      # noqa: E402
from draw_overview import offset_points         # noqa: E402
from draw_overview_jct import CROSSWALKS, TEST_CROSSWALK   # noqa: E402

SCEN = os.path.join(sg.SCEN, "bus_stop")
CFG = sg.CONFIGS
# scenario -> colour, outward offset of the drawn segment [m], label offset from the segment middle
STYLE = {
    "Bpower": ("#8c564b", 0.0, (110, 30)),
    "B301": ("#1f77b4", 0.0, (120, -40)),
    "Bmat": ("#ff7f0e", 0.0, (-10, -120)),
    "Bicee": ("#2ca02c", 0.0, (60, 70)),
}


def lines_for(rows):
    """rows of one stop: its own scenario plus <stop>c (Bonc, no parked cars) and <stop>d (departure)."""
    by = {}
    extra = []
    clr = [json.loads(r["params_json"]) for r in rows if r["scenario_id"].endswith("c")]
    dep = [json.loads(r["params_json"]) for r in rows if r["scenario_id"].endswith("d")]
    for r in rows:
        if r["scenario_id"][-1] in "cd":
            continue
        p = json.loads(r["params_json"])
        by.setdefault(p["variant"], []).append(p)
    if clr:
        extra.append("Bonc, no parked cars, dt " + "/".join(f"{v:g}" for v in sorted((p['dt'] for p in clr), reverse=True)) + " s")
    if dep:
        extra.append("ego leaves the bay, buses from behind 2 + 2, gap "
                     + "/".join(f"{v:g}" for v in sorted(p['gap_s'] for p in dep)) + " s")
    out = []
    if "A" in by:
        out.append("A bus in the bay, over the line p " + "/".join(f"{v:g}" for v in sorted({p["p"] for p in by["A"]})) + " m")
    if "B" in by:
        out.append(f"B bus stopped in the lane, leaves after {by['B'][0]['dwell_s']:g} s")
    if "Bonc" in by:
        out.append("Bonc B + oncoming car, dt " + "/".join(f"{v:g}" for v in sorted((p['dt'] for p in by["Bonc"]), reverse=True)) + " s")
    if "D" in by:
        out.append("D bus pulls out, ego ttc " + "/".join(f"{v:g}" for v in sorted(p['ttc'] for p in by["D"])) + " s")
    if "A" in by and any("shoulder" in p for p in by["A"]):
        out.append("  A x overtaking-side parking: none/sparse/dense/abreast")
    if "C" in by:
        out.append("C B + parked up to the bus: blocked, wait (T_max + dwell)")
    if "Aopp" in by:
        out.append("Aopp A + car stopped in the opposite lane, p " + "/".join(f"{v:g}" for v in sorted(p['p'] for p in by["Aopp"])) + " m")
    if "Copp" in by:
        out.append("Copp B + car stopped in the opposite lane: blocked, wait")
    return out + extra


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--configs", default=os.path.join(CFG, "bus_v33_v2.csv"))
    ap.add_argument("--out", default=os.path.join(SCEN, "figs", "overview_bus.png"))
    a = ap.parse_args()
    cfg = list(csv.DictReader(open(a.configs)))

    geo = sg.Geo()
    lanes = draw_scenario._lane_edges(geo)
    xs, ys = [], []
    for pts in lanes.values():
        xs += [p[3][0] for p in pts]
        ys += [p[3][1] for p in pts]
    pad = 30
    xmin, xmax, ymin, ymax = min(xs) - pad, max(xs) + pad + 70, min(ys) - pad, max(ys) + pad
    fig, ax = plt.subplots(figsize=(15 * (xmax - xmin) / (ymax - ymin) + 2, 15))
    for (_road, _sec, _lane, kind), pts in lanes.items():
        poly = [p[1] for p in pts] + [p[2] for p in reversed(pts)]
        fc, ec = ("#ece6d6", "none") if kind == "parking" else ("#e4e4e4", "#c8c8c8")
        ax.add_patch(Polygon(poly, closed=True, fc=fc, ec=ec, lw=0.3, zorder=1))
    loop = [geo.point_at(s)[:2] for s in [k * 2.0 for k in range(int(geo.L / 2) + 1)]]
    ax.plot(*zip(*loop), color="#555555", lw=1.0, zorder=2, label="main loop (CCW)")
    s = 40.0
    while s < geo.L:
        x, y, yaw = geo.point_at(s)
        ax.annotate("", xy=(x + 9 * math.cos(yaw), y + 9 * math.sin(yaw)), xytext=(x, y),
                    arrowprops=dict(arrowstyle="-|>", color="#555555", lw=1.2, mutation_scale=14),
                    zorder=3)
        s += 80.0
    for name, (x, y) in sg.BUS_STOPS.items():
        ax.plot(x, y, "^", ms=7, color="#777777", zorder=5)
        ax.text(x - 5, y, f"stop {name}", fontsize=7, color="#777777", ha="right", va="center",
                zorder=5)
    ax.plot([], [], "^", color="#777777", label="bus stop")
    cw = [tuple(c["requested_offline_xy_m"]) for c in json.load(open(CROSSWALKS))] + [TEST_CROSSWALK]
    for x, y in cw:
        ax.plot(x, y, "s", ms=7, mfc="white", mec="#0a6fb5", mew=1.8, zorder=7)
    ax.plot([], [], "s", mfc="white", mec="#0a6fb5", mew=1.8, label="crosswalk (map v3.3)")
    for jid, a_s, b_s, _ in geo.junction_spans():
        x, y, _ = geo.point_at((a_s + b_s) / 2)
        ax.plot(x, y, "o", ms=9, mfc="none", mec="#e6a000", mew=1.6, zorder=6)
        ax.text(x + 7, y - 7, f"J{jid}", fontsize=7, color="#b07800", zorder=6)

    for sid, (color, off, (ldx, ldy)) in STYLE.items():
        path = os.path.join(SCEN, f"{sid}.yaml")
        if not os.path.exists(path):
            continue
        sc = yaml.safe_load(open(path))
        rows = [r for r in cfg if r["scenario_id"] in (sid, sid + "c", sid + "d")]
        if not rows:                 # B301: out of the set v2 (road surface at the 301 stop, 12-02)
            continue
        seg = sc["segment"]
        pts = offset_points(geo, seg["loop_s"]["start"], seg["loop_s"]["end_line"], off)
        ax.plot(*zip(*pts), color=color, lw=4.0, solid_capstyle="butt", zorder=8, alpha=0.9)
        (xa, ya), (xb, yb) = pts[-2], pts[-1]
        ax.annotate("", xy=(xb, yb), xytext=(xa, ya),
                    arrowprops=dict(arrowstyle="-|>", color=color, lw=2, mutation_scale=20), zorder=9)
        ax.plot(*pts[0], "o", ms=7, mfc="white", mec=color, mew=2, zorder=9)
        bus = next(a_ for a_ in sc["actors"] if a_["id"] == "coach_B")["spawn"]
        cp = {"x": bus["x"], "y": bus["y"]}
        ax.plot(cp["x"], cp["y"], "s", color=color, ms=11, mec="k", zorder=10)
        grade = next((n.split("grade ")[-1] for n in sc["notes"] if "grade " in n), "")
        kind = sc["notes"][0]
        head = (f"{sid}: {kind}\n{grade.split(',')[0]} at the bus, "
                f"{seg['length_m']:g} m, {len(rows)} configs")
        mx, my = pts[len(pts) // 2]
        ax.annotate(head + "\n" + "\n".join(lines_for(rows)), (cp["x"], cp["y"]),
                    xytext=(mx + ldx, my + ldy), fontsize=8, color=color, weight="bold",
                    ha="center", va="center",
                    bbox=dict(boxstyle="round,pad=0.3", fc="white", ec=color, lw=1.2, alpha=0.93),
                    arrowprops=dict(arrowstyle="-", color=color, lw=1), zorder=11)
    ax.plot([], [], "s", color="#999999", mec="k", label="bus (B: in the ego lane)")
    ax.plot([], [], color="k", lw=3, label="segment (arrow = ego direction)")
    span = xmax - xmin
    draw_scenario._scale_and_north(ax, xmin + span * 0.04, ymin + span * 0.04, span)
    ax.set_xlim(xmin, xmax)
    ax.set_ylim(ymin, ymax)
    ax.set_aspect("equal")
    ax.set_xlabel("x [m] (map frame, east)")
    ax.set_ylabel("y [m] (north)")
    ax.set_title("Bus-stop scenarios: map v3.3, ego cruise 20 km/h\n"
                 f"{len(cfg)} configs; B / Bonc: waiting behind the bus = TIMEOUT (T_max not extended)",
                 fontsize=11)
    ax.legend(loc="center", bbox_to_anchor=(0.40, 0.50), fontsize=8, framealpha=0.9)
    fig.tight_layout()
    fig.savefig(a.out, dpi=110)
    plt.close(fig)
    print(a.out)


if __name__ == "__main__":
    main()
