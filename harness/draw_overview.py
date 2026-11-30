#!/usr/bin/env python3
"""Whole-map overview of the candidate scenario segments (no CARLA server).

  python3 draw_overview.py [--out eval/scenarios/figs/overview.png]

Draws every driving lane, the counter-clockwise main loop with direction arrows and
loop-distance ticks, the loop junctions, bus stops, the default spawn, and each
scenario segment (start -> judge line, ego direction) read from eval/scenarios/*.yaml.
E2a shares road with E1, so it is drawn 7 m to the outside of the loop (its judge
line moves with it); every other segment is drawn on the lane.
"""

from __future__ import annotations

import argparse
import glob
import math
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt                 # noqa: E402
import yaml                                     # noqa: E402
from matplotlib.patches import Polygon          # noqa: E402

import draw_scenario                            # noqa: E402
import scenario_geom as sg                      # noqa: E402

DEFAULT_SPAWN = (110.829, -19.024)              # map frame, loop s = 47

# group -> colour, outward offset of the drawn segment [m], label offset [m] (dx, dy)
GROUPS = {
    "E1":     ("#1f77b4", 0.0, (-80, -20)),
    "E2a":    ("#17becf", 7.0, (75, 0)),
    "J67":    ("#d62728", 0.0, (75, -45)),
    "J74":    ("#ff7f0e", 0.0, (85, -70)),
    "O_power": ("#8c564b", 0.0, (95, 10)),
}
NOTES = {
    "E1": "from the default spawn",
    "E2a": "downhill -3.5 %",
    "J67": "left turn (+128 deg)",
    "J74": "left turn (+94 deg)",
    "O_power": "bus at power stop, uphill +4.9 %\nA in bay / B, C stopped in lane",
}


def group_of(sid):
    if sid.startswith("J"):
        return sid.split("_J")[0]
    return "O_power" if sid.startswith("O_power") else sid


def offset_points(geo, s0, s1, off, step=2.0):
    pts, s = [], s0
    while s <= s1:
        x, y, yaw = geo.point_at(s)
        # CCW loop: the outside is on the right of the travel direction
        pts.append((x + off * math.sin(yaw), y - off * math.cos(yaw)))
        s += step
    return pts


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--dir", default=sg.SCEN)
    parser.add_argument("--out", default=None)
    args = parser.parse_args()
    out = args.out or os.path.join(args.dir, "figs", "overview.png")

    geo = sg.Geo()
    lanes = draw_scenario._lane_edges(geo)
    segs = {}
    for path in sorted(glob.glob(os.path.join(args.dir, "*.yaml"))):
        sc = yaml.safe_load(open(path))
        segs.setdefault(group_of(sc["id"]), (sc["segment"], [])) [1].append(sc["id"])

    xs, ys = [], []
    for pts in lanes.values():
        xs += [p[3][0] for p in pts]
        ys += [p[3][1] for p in pts]
    pad = 30
    xmin, xmax, ymin, ymax = min(xs) - pad, max(xs) + pad, min(ys) - pad, max(ys) + pad
    fig, ax = plt.subplots(figsize=(15 * (xmax - xmin) / (ymax - ymin) + 2, 15))
    for (_road, _sec, _lane, kind), pts in lanes.items():
        poly = [p[1] for p in pts] + [p[2] for p in reversed(pts)]
        if kind == "parking":
            ax.add_patch(Polygon(poly, closed=True, fc="#ece6d6", ec="none", zorder=1))
        else:
            ax.add_patch(Polygon(poly, closed=True, fc="#e4e4e4", ec="#c8c8c8", lw=0.3, zorder=1))

    # main loop with direction arrows and s ticks
    loop = [geo.point_at(s)[:2] for s in [k * 2.0 for k in range(int(geo.L / 2) + 1)]]
    ax.plot(*zip(*loop), color="#555555", lw=1.0, zorder=2, label="main loop (CCW)")
    s = 40.0
    while s < geo.L:
        x, y, yaw = geo.point_at(s)
        ax.annotate("", xy=(x + 9 * math.cos(yaw), y + 9 * math.sin(yaw)), xytext=(x, y),
                    arrowprops=dict(arrowstyle="-|>", color="#555555", lw=1.2, mutation_scale=14),
                    zorder=3)
        s += 80.0
    for s in range(0, int(geo.L), 250):
        x, y, yaw = geo.point_at(s)
        ix, iy = x - 14 * math.sin(yaw), y + 14 * math.cos(yaw)       # inside of the loop
        ax.plot([x, ix], [y, iy], color="#888888", lw=0.8, zorder=2)
        ax.text(ix - 3 * math.sin(yaw), iy + 3 * math.cos(yaw), f"s={s}", fontsize=7,
                color="#666666", ha="center", va="center", zorder=3)

    # loop junctions
    used = {int(g[1:]) for g in GROUPS if g.startswith("J")}
    for jid, a, b, _ in geo.junction_spans():
        x, y, yaw = geo.point_at((a + b) / 2)
        ix, iy = x - 24 * math.sin(yaw), y + 24 * math.cos(yaw)
        if jid == 54:                         # clear of the stop energy label
            ix, iy = x + 45, y + 35
        ax.plot(x, y, "o", ms=9, mfc="none", mec="#e6a000", mew=2, zorder=6)
        ax.text(ix, iy, f"J{jid}" + ("" if jid in used or jid == 87 else "\n(T, not used)"),
                fontsize=9, color="#b07800", weight="bold", ha="center", va="center", zorder=6)

    # bus stops and default spawn
    for name, (x, y) in sg.BUS_STOPS.items():
        right = name == "302"                     # left side is covered by E1/E2c
        ax.plot(x, y, "^", ms=8, color="#444444", zorder=12 if right else 6)
        ax.text(x + 30 if right else x - 6, y, f"stop {name}", fontsize=8, color="#444444",
                ha="left" if right else "right", va="center",
                zorder=12, bbox=dict(fc="white", ec="none", alpha=0.7, pad=0.5))
    ax.plot([], [], "^", color="#444444", label="bus stop")
    ax.plot(*DEFAULT_SPAWN, "*", ms=13, color="k", zorder=12, label="default spawn (= E1 start)")

    # scenario segments
    for grp, (seg, ids) in segs.items():
        color, off, (ldx, ldy) = GROUPS.get(grp, ("k", 6.0, (40, 40)))
        s0, s1 = seg["loop_s"]["start"], seg["loop_s"]["end_line"]
        pts = offset_points(geo, s0, s1, off)
        unused = False
        ax.plot(*zip(*pts), color=color, lw=2.5 if unused else 4.5, ls="--" if unused else "-",
                solid_capstyle="butt", zorder=8, alpha=0.95)
        (xa, ya), (xb, yb) = pts[-2], pts[-1]
        ax.annotate("", xy=(xb, yb), xytext=(xa, ya),
                    arrowprops=dict(arrowstyle="-|>", color=color, lw=2, mutation_scale=22), zorder=9)
        ax.plot(*pts[0], "o", ms=8, mfc="white", mec=color, mew=2.2, zorder=9)
        # judge line (true position, on the lane)
        line = seg["end_line"]
        yaw = math.radians(line["yaw_deg"])
        h = line["half_width_m"]
        lx, ly = line["x"] + off * math.sin(yaw), line["y"] - off * math.cos(yaw)
        ax.plot([lx + h * math.sin(yaw), lx - h * math.sin(yaw)],
                [ly - h * math.cos(yaw), ly + h * math.cos(yaw)],
                color="red", lw=2.5, zorder=10)
        mx, my = pts[len(pts) // 2]
        variants = "/".join(i.split("_")[-1] for i in ids) if len(ids) > 1 else ""
        title = f"{grp}" + (f" ({variants})" if variants else "")
        text = f"{title}\n{seg['length_m']:g} m, T_max {seg['T_max_s']:g} s\n{NOTES.get(grp, '')}"
        ax.annotate(text, (mx, my), xytext=(mx + ldx, my + ldy), fontsize=9,
                    color="#888888" if unused else color, weight="bold", ha="center", va="center",
                    bbox=dict(boxstyle="round,pad=0.3", fc="white", ec=color, lw=1.2, alpha=0.9),
                    arrowprops=dict(arrowstyle="-", color=color, lw=1), zorder=11)
    ax.plot([], [], "o", mfc="white", mec="k", label="segment start")
    ax.plot([], [], color="k", lw=3, label="segment (arrow = ego direction)")
    ax.plot([], [], color="red", lw=2.5, label="judge line")

    span = xmax - xmin
    draw_scenario._scale_and_north(ax, xmin + span * 0.04, ymin + span * 0.04, span)
    ax.set_xlim(xmin, xmax)
    ax.set_ylim(ymin, ymax)
    ax.set_aspect("equal")
    ax.set_xlabel("x [m] (map frame, east)")
    ax.set_ylabel("y [m] (north)")
    ax.set_title("Scenario candidates on the SNU map\n(main loop counter-clockwise, "
                 f"L = {geo.L:.1f} m; E2a drawn 7 m outside the lane)", fontsize=11)
    ax.legend(loc="center", bbox_to_anchor=(0.39, 0.56), fontsize=8, framealpha=0.9)
    fig.tight_layout()
    fig.savefig(out, dpi=110)
    plt.close(fig)
    print(out)


if __name__ == "__main__":
    main()
