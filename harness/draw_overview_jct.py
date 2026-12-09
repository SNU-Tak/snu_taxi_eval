#!/usr/bin/env python3
"""Overview of the junction scenario version (no CARLA server, 2026-11-30).

  python3 draw_overview_jct.py [--configs configs/jct_v33_v7.csv]
                               [--held configs/jct_v33_v6_held.csv]
                               [--out scenarios/junction/figs/overview_jct.png]

Draws the map, the counter-clockwise main loop, the four loop junctions with their scenario
segment (start -> judge line), and per junction a box listing the configs of the test list
(J0 free pass, J1 vehicle from the side leg as dt / v_o pairs, J2 lead car) and the held pairs.
Crosswalk markings added in map v3.3 are drawn for the next scenario family.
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

SCEN = os.path.join(sg.SCEN, "junction")
CFG = sg.CONFIGS
CROSSWALKS = os.path.join(os.environ.get("SNU_TAXI_ASSETS", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "assets", "carla_assets")),
                          "snu_crosswalks", "placements.json")
TEST_CROSSWALK = (109.3, -15.0)                 # 302 test crosswalk (pedestrian demo handoff), map frame

# junction -> colour, outward offset of the drawn segment [m], label offset from the segment middle
STYLE = {
    "J17": ("#2ca02c", 0.0, (105, -35)),
    "J67": ("#d62728", 6.0, (95, 75)),
    "J54": ("#9467bd", 0.0, (-15, 95)),
    "J74": ("#ff7f0e", 6.0, (-15, -135)),
}
LEAD = {"slow": "slow 2 m/s", "stopgo": "stop 4 s"}


def describe(rows):
    """Text lines for one junction from its config rows."""
    j1 = {}
    j2 = []
    j0 = 0
    for r in rows:
        p = json.loads(r["params_json"])
        fam = r["scenario_id"].split("_")[1]
        if fam == "J0":
            j0 += 1
        elif fam == "J1":
            j1.setdefault(p["v_o"], []).append(p["dt"])
        else:
            j2.append(f"stop {p['stop_s']:g} s" if "stop_s" in p else LEAD[p["lead_mode"]])
    lines = [f"J0 free pass x{j0}"]
    for v_o in sorted(j1, reverse=True):
        dts = "/".join(f"{d:+g}" for d in sorted(j1[v_o]))
        lines.append(f"J1 v_o {v_o:g}: dt {dts}")
    order = lambda x: (0, 0) if x.startswith("slow") else (1, float(x.split()[1]))  # noqa: E731
    lines.append("J2 lead: " + ", ".join(sorted(j2, key=order)))
    return lines, j0, sum(len(v) for v in j1.values()), len(j2)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--configs", default=os.path.join(CFG, "jct_v33_v7.csv"))
    ap.add_argument("--held", default=os.path.join(CFG, "jct_v33_v6_held.csv"),
                    help="pairs to mark: in v6 they are in the test list too (rear / side merge)")
    ap.add_argument("--out", default=os.path.join(SCEN, "figs", "overview_jct.png"))
    a = ap.parse_args()
    test = list(csv.DictReader(open(a.configs)))
    held = list(csv.DictReader(open(a.held))) if os.path.exists(a.held) else []

    geo = sg.Geo()
    lanes = draw_scenario._lane_edges(geo)
    xs, ys = [], []
    for pts in lanes.values():
        xs += [p[3][0] for p in pts]
        ys += [p[3][1] for p in pts]
    pad = 30
    xmin, xmax, ymin, ymax = min(xs) - pad, max(xs) + pad + 60, min(ys) - pad, max(ys) + pad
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

    cw = [tuple(c["requested_offline_xy_m"]) for c in json.load(open(CROSSWALKS))] \
        if os.path.exists(CROSSWALKS) else []
    cw.append(TEST_CROSSWALK)
    for x, y in cw:
        ax.plot(x, y, "s", ms=7, mfc="#ffffff", mec="#0a6fb5", mew=1.8, zorder=7)
    ax.plot([], [], "s", mfc="white", mec="#0a6fb5", mew=1.8, label=f"crosswalk (map v3.3, {len(cw)})")

    totals = [0, 0, 0]
    for jid, a_s, b_s, _ in geo.junction_spans():
        grp = f"J{jid}"
        x, y, _ = geo.point_at((a_s + b_s) / 2)
        ax.plot(x, y, "o", ms=10, mfc="none", mec="#e6a000", mew=2, zorder=6)
        if grp not in STYLE:
            ax.text(x + 8, y - 8, grp, fontsize=8, color="#b07800", zorder=6)
            continue
        color, off, (ldx, ldy) = STYLE[grp]
        sc1 = yaml.safe_load(open(os.path.join(SCEN, f"{grp}_J1.yaml")))
        seg, junc = sc1["segment"], sc1["junction"]
        kind = sc1["actors"][0]["release"]["conflict_kind"]
        turn = next((n for n in sc1["notes"] if "heading change" in n), "")
        turn = turn.split("heading change ")[-1].rstrip(")").replace("-0 deg", "0 deg") if turn else ""
        verb = {"merge": "merges", "crossing": "crosses"}.get(kind, kind)
        pts = offset_points(geo, seg["loop_s"]["start"], seg["loop_s"]["end_line"], off)
        ax.plot(*zip(*pts), color=color, lw=4.5, solid_capstyle="butt", zorder=8, alpha=0.95)
        (xa, ya), (xb, yb) = pts[-2], pts[-1]
        ax.annotate("", xy=(xb, yb), xytext=(xa, ya),
                    arrowprops=dict(arrowstyle="-|>", color=color, lw=2, mutation_scale=22), zorder=9)
        ax.plot(*pts[0], "o", ms=8, mfc="white", mec=color, mew=2.2, zorder=9)
        line = seg["end_line"]
        yaw = math.radians(line["yaw_deg"])
        h = line["half_width_m"]
        lx, ly = line["x"] + off * math.sin(yaw), line["y"] - off * math.cos(yaw)
        ax.plot([lx + h * math.sin(yaw), lx - h * math.sin(yaw)],
                [ly - h * math.cos(yaw), ly + h * math.cos(yaw)], color="red", lw=2.5, zorder=10)

        rows = [r for r in test if r["scenario_id"].startswith(grp + "_")]
        lines, n0, n1, n2 = describe(rows)
        totals = [totals[0] + n0, totals[1] + n1, totals[2] + n2]
        hl = [json.loads(r["params_json"]) for r in held if r["scenario_id"].startswith(grp + "_")]
        if hl:
            lines.append("  of which rear / side merge: " + ", ".join(f"dt {p['dt']:+g}" for p in hl))
        head = (f"{grp}: ego {junc['ego_movement']} ({turn}), side car {verb}\n"
                f"{seg['length_m']:g} m, T_max {seg['T_max_s']:g} s, {len(rows)} configs")
        mx, my = pts[len(pts) // 2]
        ax.annotate(head + "\n" + "\n".join(lines), (mx, my), xytext=(mx + ldx, my + ldy),
                    fontsize=8.5, color=color, ha="center", va="center", weight="bold",
                    bbox=dict(boxstyle="round,pad=0.35", fc="white", ec=color, lw=1.3, alpha=0.93),
                    arrowprops=dict(arrowstyle="-", color=color, lw=1), zorder=11)
    ax.plot([], [], "o", mfc="none", mec="#e6a000", mew=2, label="loop junction")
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
    n = sum(totals)
    ax.set_title("Junction scenarios: map v3.3, ego cruise 20 km/h\n"
                 f"{n} configs (J0 {totals[0]}, J1 {totals[1]}, J2 {totals[2]}; "
                 f"{len(held)} rear / side merge); dt < 0: side car first", fontsize=11)
    ax.legend(loc="center", bbox_to_anchor=(0.40, 0.50), fontsize=8, framealpha=0.9)
    fig.tight_layout()
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    fig.savefig(a.out, dpi=110)
    plt.close(fig)
    print(a.out)


if __name__ == "__main__":
    main()
