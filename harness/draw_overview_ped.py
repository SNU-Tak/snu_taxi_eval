#!/usr/bin/env python3
"""Overview of the pedestrian scenario version (no CARLA server, 2026-11-30).

  python3 draw_overview_ped.py [--configs configs/ped_v33_v2.csv]
                               [--out scenarios/pedestrian/figs/overview_ped.png]

Map, counter-clockwise main loop, the crosswalk markings of map v3.3, and per pedestrian scenario
its segment (start -> judge line) and a box with the grade at the conflict point and its configs.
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

SCEN = os.path.join(sg.SCEN, "pedestrian")
CFG = sg.CONFIGS
# scenario -> colour, outward offset of the drawn segment [m], label offset from the segment middle
STYLE = {
    "P302": ("#1f77b4", 0.0, (140, -40)),
    "W200": ("#d62728", 6.0, (125, -25)),
    "P03": ("#2ca02c", 0.0, (120, -70)),
    "P04": ("#17becf", 6.0, (125, 65)),
    "P06": ("#9467bd", 0.0, (-10, 100)),
    "P07": ("#ff7f0e", 6.0, (40, -110)),
    "P09": ("#8c564b", 0.0, (40, 75)),
}


def lines_for(rows):
    walk = {}
    run = {}
    extra = []
    for r in rows:
        p = json.loads(r["params_json"])
        if p.get("variant") == "group":           # <id>g (12-02): three walkers at once
            extra.append("3 walkers at once (" + ("all from the gap" if r["scenario_id"].startswith("W")
                                                  else "2 right + 1 left") + "), ttc 2/2.4/2.2 s")
            continue
        if p["ped_mode"] == "cross" and p.get("profile", "walk") != "walk":
            run.setdefault(p["profile"], set()).add(p["ttc"])
        elif p["ped_mode"] == "cross":
            walk.setdefault(p.get("variant", "right"), set()).add(p["ttc"])
        elif p["ped_mode"] == "stop_mid":
            extra.append(f"stop mid-lane {p['t_extra']:g} s (ttc {p['ttc']:g})")
        else:
            extra.append("wait at curb (no crossing)")
    out = []
    for side in ("right", "left"):
        if side in walk:
            out.append(f"walk from {side}: ttc " + "/".join(f"{t:g}" for t in sorted(walk[side], reverse=True)) + " s")
    if run:
        leads = sorted(set().union(*run.values()), reverse=True)
        out.append(f"run x{len(run)} (dash, stand-dash, hesitate): "
                   + "/".join(f"{t:g}" for t in leads) + " s before the ego")
    return out + sorted(extra, key=lambda x: (not x.startswith("stop"), x.startswith("3 walkers")))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--configs", default=os.path.join(CFG, "ped_v33_v2.csv"))
    ap.add_argument("--out", default=os.path.join(SCEN, "figs", "overview_ped.png"))
    ap.add_argument("--note", default="", help="extra title line (12-07: official count and the excluded configs)")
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
        seg = sc["segment"]
        pts = offset_points(geo, seg["loop_s"]["start"], seg["loop_s"]["end_line"], off)
        ax.plot(*zip(*pts), color=color, lw=4.0, solid_capstyle="butt", zorder=8, alpha=0.9)
        (xa, ya), (xb, yb) = pts[-2], pts[-1]
        ax.annotate("", xy=(xb, yb), xytext=(xa, ya),
                    arrowprops=dict(arrowstyle="-|>", color=color, lw=2, mutation_scale=20), zorder=9)
        ax.plot(*pts[0], "o", ms=7, mfc="white", mec=color, mew=2, zorder=9)
        cp = sc["actors"][0]["release"]["conflict_point"]
        ax.plot(cp["x"], cp["y"], "x", color="red", ms=10, mew=2.5, zorder=10)
        rows = [r for r in cfg if r["scenario_id"] in (sid, sid + "g")]
        grade = next((n.split("grade ")[-1] for n in sc["notes"] if "grade " in n), "")
        kind = "jaywalk, walker spawned at release, 1.5 m/s" if sc["family"] == "W" \
            else "crosswalk, walker waits on the sidewalk, 1.25 m/s"
        head = (f"{sid}: {kind}\n{grade.split(',')[0]} at the conflict point, "
                f"{seg['length_m']:g} m, {len(rows)} configs")
        mx, my = pts[len(pts) // 2]
        ax.annotate(head + "\n" + "\n".join(lines_for(rows)), (cp["x"], cp["y"]),
                    xytext=(mx + ldx, my + ldy), fontsize=8, color=color, weight="bold",
                    ha="center", va="center",
                    bbox=dict(boxstyle="round,pad=0.3", fc="white", ec=color, lw=1.2, alpha=0.93),
                    arrowprops=dict(arrowstyle="-", color=color, lw=1), zorder=11)
    ax.plot([], [], "x", color="red", mew=2.5, label="conflict point (walker path x ego lane)")
    ax.plot([], [], color="k", lw=3, label="segment (arrow = ego direction)")
    span = xmax - xmin
    draw_scenario._scale_and_north(ax, xmin + span * 0.04, ymin + span * 0.04, span)
    ax.set_xlim(xmin, xmax)
    ax.set_ylim(ymin, ymax)
    ax.set_aspect("equal")
    ax.set_xlabel("x [m] (map frame, east)")
    ax.set_ylabel("y [m] (north)")
    n_p = sum(r["family"] == "P" for r in cfg)
    ax.set_title("Pedestrian scenarios: map v3.3, ego cruise 20 km/h\n"
                 f"{len(cfg)} configs: crosswalk {n_p}, jaywalk {len(cfg) - n_p}; "
                 "ttc = ego time to the conflict point when the walker reaches the ego lane"
                 + (f"\n{a.note}" if a.note else ""),
                 fontsize=11)
    ax.legend(loc="center", bbox_to_anchor=(0.40, 0.50), fontsize=8, framealpha=0.9)
    fig.tight_layout()
    fig.savefig(a.out, dpi=110)
    plt.close(fig)
    print(a.out)


if __name__ == "__main__":
    main()
