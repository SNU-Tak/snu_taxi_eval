"""Shared background of the scenario overview figures (no CARLA server).

base_map() draws the lanes, the counter-clockwise main loop with direction arrows, bus stops,
crosswalks and loop junctions, and returns (fig, ax, geo, extent); finish() adds the scale, the
labels and saves.
"""

from __future__ import annotations

import json
import math
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt                 # noqa: E402
from matplotlib.patches import Polygon          # noqa: E402

import draw_scenario                            # noqa: E402
import scenario_geom as sg                      # noqa: E402
from draw_overview import offset_points         # noqa: E402,F401  (re-exported)
from draw_overview_jct import CROSSWALKS, TEST_CROSSWALK   # noqa: E402


def base_map(pad=30.0, extra_right=70.0, height=15.0):
    geo = sg.Geo()
    lanes = draw_scenario._lane_edges(geo)
    xs, ys = [], []
    for pts in lanes.values():
        xs += [p[3][0] for p in pts]
        ys += [p[3][1] for p in pts]
    xmin, xmax = min(xs) - pad, max(xs) + pad + extra_right
    ymin, ymax = min(ys) - pad, max(ys) + pad
    fig, ax = plt.subplots(figsize=(height * (xmax - xmin) / (ymax - ymin) + 2, height))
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
    if os.path.exists(CROSSWALKS):
        cw = [tuple(c["requested_offline_xy_m"]) for c in json.load(open(CROSSWALKS))] + [TEST_CROSSWALK]
        for x, y in cw:
            ax.plot(x, y, "s", ms=7, mfc="white", mec="#0a6fb5", mew=1.8, zorder=7)
        ax.plot([], [], "s", mfc="white", mec="#0a6fb5", mew=1.8, label="crosswalk (map v3.3)")
    for jid, a_s, b_s, _ in geo.junction_spans():
        x, y, _ = geo.point_at((a_s + b_s) / 2)
        ax.plot(x, y, "o", ms=9, mfc="none", mec="#e6a000", mew=1.6, zorder=6)
        ax.text(x + 7, y - 7, f"J{jid}", fontsize=7, color="#b07800", zorder=6)
    return fig, ax, geo, (xmin, xmax, ymin, ymax)


def segment(ax, geo, s0, s1, color, off=0.0, lw=4.0):
    """Ego segment from loop s0 to the judge line s1 (arrow = ego direction); returns its points."""
    pts = offset_points(geo, s0, s1, off)
    ax.plot(*zip(*pts), color=color, lw=lw, solid_capstyle="butt", zorder=8, alpha=0.9)
    (xa, ya), (xb, yb) = pts[-2], pts[-1]
    ax.annotate("", xy=(xb, yb), xytext=(xa, ya),
                arrowprops=dict(arrowstyle="-|>", color=color, lw=2, mutation_scale=20), zorder=9)
    ax.plot(*pts[0], "o", ms=7, mfc="white", mec=color, mew=2, zorder=9)
    return pts


def label(ax, text, anchor, at, color, fontsize=8):
    ax.annotate(text, anchor, xytext=at, fontsize=fontsize, color=color, weight="bold",
                ha="center", va="center",
                bbox=dict(boxstyle="round,pad=0.3", fc="white", ec=color, lw=1.2, alpha=0.93),
                arrowprops=dict(arrowstyle="-", color=color, lw=1), zorder=11)


def finish(fig, ax, extent, title, out, legend_at=(0.40, 0.50)):
    xmin, xmax, ymin, ymax = extent
    ax.plot([], [], color="k", lw=3, label="segment (arrow = ego direction)")
    span = xmax - xmin
    draw_scenario._scale_and_north(ax, xmin + span * 0.04, ymin + span * 0.04, span)
    ax.set_xlim(xmin, xmax)
    ax.set_ylim(ymin, ymax)
    ax.set_aspect("equal")
    ax.set_xlabel("x [m] (map frame, east)")
    ax.set_ylabel("y [m] (north)")
    ax.set_title(title, fontsize=11)
    ax.legend(loc="center", bbox_to_anchor=legend_at, fontsize=8, framealpha=0.9)
    fig.tight_layout()
    os.makedirs(os.path.dirname(out), exist_ok=True)
    fig.savefig(out, dpi=110)
    plt.close(fig)
    print(out)


def grade_range(geo, s0, s1, step=5.0, window=10.0):
    """(steepest downhill, steepest uphill) grade [%] over `window` m stretches along the loop."""
    g, s = [], s0
    while s + window <= s1:
        g.append(100.0 * (geo.z_at(s + window) - geo.z_at(s)) / window)
        s += step
    return (min(g), max(g)) if g else (0.0, 0.0)
