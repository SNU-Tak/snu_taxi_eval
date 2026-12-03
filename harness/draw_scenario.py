"""Top-down scenario figures for build_scenarios.py (map frame, north up)."""

from __future__ import annotations

import math

import carla
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt                       # noqa: E402
from matplotlib.patches import FancyArrow, Polygon    # noqa: E402

from scenario_geom import DIMS, body_dims, box        # noqa: E402

_LANES = None


def _lane_edges(geo):
    """{(road, section, lane, type): [(s, left_xy, right_xy, centre_xy)]} for driving and
    parking lanes, from the offline map (cached)."""
    global _LANES
    if _LANES is not None:
        return _LANES
    lanes = {}
    def add(w, kind):
        loc, r = w.transform.location, w.transform.get_right_vector()
        h = w.lane_width / 2
        left = (loc.x - r.x * h, -(loc.y - r.y * h))
        right = (loc.x + r.x * h, -(loc.y + r.y * h))
        lanes.setdefault((w.road_id, w.section_id, w.lane_id, kind), []).append(
            (w.s, left, right, (loc.x, -loc.y), w.is_junction))
    for w in geo.map.generate_waypoints(1.0):
        add(w, "driving")
    for (road, lane), length in geo.parking_lanes().items():
        s = 0.5
        while s < length:
            w = geo.map.get_waypoint_xodr(road, lane, s)
            if w is not None:
                add(w, "parking")
            s += 1.0
    s = 0.5                    # road 8 lane -1: the Shoulder that O drives on (user 2026-11-17)
    while True:
        w = geo.map.get_waypoint_xodr(8, -1, s)
        if w is None:
            break
        add(w, "shoulder")
        s += 1.0
    for v in lanes.values():
        v.sort(key=lambda t: t[0])
    _LANES = lanes
    return lanes


def _scale_and_north(ax, x0, y0, span):
    bar = 20.0 if span < 250 else 50.0
    ax.plot([x0, x0 + bar], [y0, y0], color="k", lw=3)
    ax.text(x0 + bar / 2, y0 + span * 0.012, f"{bar:g} m", ha="center", va="bottom", fontsize=8)
    nx_, ny_ = x0 + span * 0.92, y0
    ax.annotate("", xy=(nx_, ny_ + span * 0.07), xytext=(nx_, ny_),
                arrowprops=dict(arrowstyle="-|>", color="k", lw=1.5))
    ax.text(nx_, ny_ + span * 0.08, "N", ha="center", va="bottom", fontsize=10, weight="bold")


def _vehicle(ax, x, y, yaw, bp, body=False, **kw):
    length, width = body_dims(bp) if body else DIMS[bp]
    ax.add_patch(Polygon(box(x, y, yaw, length, width), closed=True, **kw))


def draw(builder, sc, parked_rows, path, extra=None):
    geo = builder.g
    lanes = _lane_edges(geo)
    seg = sc["segment"]
    st, goal, line = sc["ego"]["start"], sc["ego"]["planner_goal"], seg["end_line"]
    s0, s1, sg_ = seg["loop_s"]["start"], seg["loop_s"]["end_line"], seg["loop_s"]["planner_goal"]
    route = [geo.point_at(s)[:2] for s in [s0 + k for k in range(int(sg_ - s0) + 1)]]
    xs = [p[0] for p in route] + [r["x"] for r in parked_rows]
    ys = [p[1] for p in route] + [r["y"] for r in parked_rows]
    for a in sc["actors"]:
        if isinstance(a.get("path"), list):
            xs += [p["x"] for p in a["path"]]
            ys += [p["y"] for p in a["path"]]
        elif a["id"].startswith("flow"):            # buses from behind (departure, 12-02)
            xs.append(a["spawn"]["x"])
            ys.append(a["spawn"]["y"])
    pad = 15.0
    xmin, xmax, ymin, ymax = min(xs) - pad, max(xs) + pad, min(ys) - pad, max(ys) + pad
    span = max(xmax - xmin, ymax - ymin)
    cx, cy = (xmin + xmax) / 2, (ymin + ymax) / 2
    xmin, xmax, ymin, ymax = cx - span / 2, cx + span / 2, cy - span / 2, cy + span / 2

    fig, ax = plt.subplots(figsize=(9, 9))
    allowed_roads = set(seg["allowed_roads"])
    for (road, _sec, _lane, kind), pts in lanes.items():
        if not any(xmin - 20 <= p[3][0] <= xmax + 20 and ymin - 20 <= p[3][1] <= ymax + 20
                   for p in pts[::5] + pts[-1:]):
            continue
        poly = [p[1] for p in pts] + [p[2] for p in reversed(pts)]
        if kind == "parking":
            ax.add_patch(Polygon(poly, closed=True, fc="#e8e2d0", ec="#b0a582", lw=0.6, ls="--"))
            continue
        if kind == "shoulder":
            if sc["family"] == "O":
                ax.add_patch(Polygon(poly, closed=True, fc="#f1dfb8", ec="#c8a860", lw=0.6,
                                     hatch="//", zorder=1))
                ax.plot([], [], "s", color="#f1dfb8", label="shoulder road 8 lane -1 "
                        "(drivable for the O judge)")
            continue
        hot = road in allowed_roads
        ax.add_patch(Polygon(poly, closed=True, fc="#fff3b0" if hot else "#f2f2f2",
                             ec="#999999", lw=0.5, zorder=1))
    ax.plot(*zip(*route[:int(s1 - s0) + 1]), color="#1f77b4", lw=2.2, zorder=3,
            label="ego route (start -> judge line)")
    ax.plot(*zip(*route[int(s1 - s0):]), color="#1f77b4", lw=1.2, ls=":", zorder=3,
            label="route on to planner_goal")
    # judge line
    yaw = math.radians(line["yaw_deg"])
    nx_, ny_ = -math.sin(yaw), math.cos(yaw)
    h = line["half_width_m"]
    ax.plot([line["x"] - nx_ * h, line["x"] + nx_ * h], [line["y"] - ny_ * h, line["y"] + ny_ * h],
            color="red", lw=3, zorder=5, label="judge line (±5 m)")
    ax.plot(goal["x"], goal["y"], marker="*", ms=16, color="#d62728", zorder=6,
            label="planner_goal (line + 80 m)")
    # ego
    eyaw = math.radians(st["yaw_deg"])
    _vehicle(ax, st["x"], st["y"], eyaw, sc["ego"]["blueprint"], fc="#1f77b4", ec="k", zorder=6)
    ax.add_patch(FancyArrow(st["x"], st["y"], 7 * math.cos(eyaw), 7 * math.sin(eyaw),
                            width=0.8, color="#1f77b4", zorder=7))
    ax.annotate("ego start", (st["x"], st["y"]), xytext=(8, -12), textcoords="offset points",
                fontsize=8, color="#1f77b4")
    shoulder = [r for r in parked_rows if r["lane_id"].startswith("road8_") and
                r["lane_id"].endswith("lane-1")]
    curb = [r for r in parked_rows if r not in shoulder]
    for rows, color, label in ((curb, "#7f7f7f", "parked cars"),
                               (shoulder, "#a07a2a", "parked on the shoulder")):
        for r in rows:
            _vehicle(ax, r["x"], r["y"], math.radians(r["yaw_deg"]), r["blueprint"],
                     fc=color, ec="k", lw=0.5, zorder=4)
        if rows:
            ax.plot([], [], "s", color=color, label=f"{label} ({len(rows)})")
    if extra and "shoulder" in extra:          # O_power_A: shoulder cars by mode
        modes = extra["modes"]
        sparse = {id(r) for r in modes["sparse_gap"]}
        dense = {id(r) for r in modes["dense_gap"]}
        styles = (("sparse_gap and up", "#a07a2a", "-"), ("dense_gap and up", "#d9b46a", "-"),
                  ("dense_abreast only (beside the bus)", "none", "--"))
        for c in extra["shoulder"]:
            r = c["row"]
            k = 0 if id(r) in sparse else 1 if id(r) in dense else 2
            _vehicle(ax, r["x"], r["y"], math.radians(r["yaw_deg"]), r["blueprint"],
                     fc=styles[k][1], ec="#7a5a00", lw=0.8, ls=styles[k][2], zorder=4)
        for label, fc, ls in styles:
            ax.plot([], [], "s", mfc=fc if fc != "none" else "white", mec="#7a5a00",
                    label=f"shoulder: {label}")
    for a in sc["actors"]:
        if a.get("release", {}).get("type") == "pedestrian":
            rel = a["release"]
            c = {"ped_right": "#d81b60", "ped_left": "#8e24aa"}.get(a["id"], "#d81b60")
            ax.plot([p["x"] for p in a["path"]], [p["y"] for p in a["path"]], color=c, lw=1.8,
                    ls="--", zorder=7,
                    label=f"pedestrian {a['id'][4:]} ({rel.get('spawn_mode', 'pre')} spawn)")
            sp = a["spawn"]
            ax.plot(sp["x"], sp["y"], "o", color=c, ms=8, zorder=8)
            e = a["path"][rel["lane_entry_index"]]
            ax.plot(e["x"], e["y"], "|", color=c, ms=14, mew=2.5, zorder=8)
            cp = rel["conflict_point"]
            ax.plot(cp["x"], cp["y"], "x", color="red", ms=11, mew=3, zorder=8)
            continue
        if a["id"].startswith("coach"):
            poses = list(a["spawn_by_p"].items()) if "spawn_by_p" in a else [("", a["spawn"])]
            cols = ["#2e7d32", "#8e24aa", "#ef6c00"]
            for (p, v), c in zip(poses, cols):
                _vehicle(ax, v["x"], v["y"], math.radians(v["yaw_deg"]), a["blueprint"], body=True,
                         fc="none" if p else c, ec=c, lw=1.6, zorder=6)
                ax.plot([], [], "s", mfc="none" if p else c, mec=c,
                        label=f"bus {a['id'][6:]}" + (f" p={p} m" if p else "")
                        + f" ({a['release']['type']})")
            if isinstance(a.get("path"), list):
                ax.plot([q["x"] for q in a["path"]], [q["y"] for q in a["path"]], color="#ef6c00",
                        lw=1.6, ls="--", zorder=5, label="bus pull-out path")
            continue
        if a["id"].startswith("cross"):
            sp = a["spawn"]
            _vehicle(ax, sp["x"], sp["y"], math.radians(sp["yaw_deg"]), a["blueprint"],
                     fc="#ff7f0e", ec="k", zorder=6)
            ax.plot([p["x"] for p in a["path"]], [p["y"] for p in a["path"]], color="#ff7f0e",
                    lw=1.6, ls="--", zorder=5, label="opponent: waiting spawn + path")
            cp = a["release"]["conflict_point"]
            ax.plot(cp["x"], cp["y"], "x", color="red", ms=12, mew=3, zorder=8,
                    label=f"conflict point ({a['release']['conflict_kind']})")
            trig_s = seg["loop_s"]["start"] + a["release"]["ego_dist_start_to_conflict_m"] \
                - a["release"]["trigger_ego_dist_m"]
            tx, ty, _ = geo.point_at(trig_s)
            ax.plot(tx, ty, "D", color="purple", ms=9, zorder=8,
                    label=f"trigger (ego {a['release']['trigger_ego_dist_m']} m before conflict)")
        elif a["id"].startswith("lead"):
            sp = a["spawn"]
            _vehicle(ax, sp["x"], sp["y"], math.radians(sp["yaw_deg"]), a["blueprint"],
                     fc="#2ca02c", ec="k", zorder=6)
            ax.plot([], [], "s", color="#2ca02c", label="lead car (25 m ahead)")
            stop = a["modes"]["stopgo"]["stop"]["rear_bumper_point"]
            ax.plot(stop["x"], stop["y"], "|", color="#2ca02c", ms=18, mew=3, zorder=8,
                    label="stop-go: stop when rear bumper passes (exit + 10 m)")
        elif a["id"].startswith("flow"):           # departure scenarios (12-02): buses from behind
            colors = {"gap5": "#d62728", "gap8": "#ff7f0e", "gap12": "#1f77b4"}
            gap = a["variants"][0]
            sp = a["spawn"]
            _vehicle(ax, sp["x"], sp["y"], math.radians(sp["yaw_deg"]), a["blueprint"],
                     body=True, fc="none", ec=colors.get(gap, "k"), lw=1.6, zorder=6)
            if a["id"].startswith("flow1"):
                ax.plot([], [], "s", mfc="none", mec=colors.get(gap, "k"),
                        label=f"buses from behind, {gap[3:]} s between the pairs (start at ego t0)")
        elif a["id"].startswith("bus") and "spawn_by_p" in a:
            colors = ["#9467bd", "#8c564b", "#e377c2", "#17becf"]
            for (p, v), c in zip(a["spawn_by_p"].items(), colors):
                _vehicle(ax, v["x"], v["y"], math.radians(v["yaw_deg"]), a["blueprint"],
                         body=True, fc="none", ec=c, lw=1.6, zorder=6)
                own = next(w for w in sc["widths"] if str(w["p"]) == p)["own_lane_width_m"]
                ax.plot([], [], "s", mfc="none", mec=c,
                        label=f"bus body p={p} m (own lane left {own} m)")
        elif a["id"].startswith("bus"):
            sp = a["spawn"]
            _vehicle(ax, sp["x"], sp["y"], math.radians(sp["yaw_deg"]), a["blueprint"],
                     body=True, fc="#3a8f3a", ec="k", zorder=6)
            w = sc["widths"][0]
            ax.plot([], [], "s", color="#3a8f3a",
                    label=f"bus stopped in lane (passage {w['passage_width_m']} m, "
                          f"{'passable' if w['passable'] else 'blocked'})")
            tp = a["release"]["dwell_clock_starts"]["a_front_bumper"]["line"]
            ax.plot(tp["x"], tp["y"], "D", color="purple", ms=9, zorder=8,
                    label="dwell clock (a): ego front bumper 30 m behind the bus "
                          "(or (b) stopped within 80 m)")
    _scale_and_north(ax, xmin + span * 0.04, ymin + span * 0.04, span)
    ax.set_xlim(xmin, xmax)
    ax.set_ylim(ymin, ymax)
    ax.set_aspect("equal")
    ax.set_xlabel("x [m] (map frame, east)")
    ax.set_ylabel("y [m] (north)")
    extra_t = (" + dwell_s" if seg.get("t_max_extra_s") == "${dwell_s}" else " + t_max_extra_s") if seg.get("t_max_extra_s") else ""
    ax.set_title(f"{sc['id']}  length {seg['length_m']} m, T_max {seg['T_max_s']} s{extra_t}  "
                 f"(allowed roads {seg['allowed_roads']} highlighted)", fontsize=10)
    ax.legend(loc="upper left", fontsize=7, framealpha=0.85)
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)


def draw_profiles(builder, path):
    z, step, picked = builder.e2_profiles
    fig, ax = plt.subplots(figsize=(10, 4))
    s = [i * step for i in range(len(z))]
    ax.plot(s, z, color="#999999", lw=1, label="loop elevation (xodr)")
    for tag, w, c in zip("abc", picked, ("#1f77b4", "#d62728", "#2ca02c")):
        i0, i1 = int(w["s0"] / step), int(w["s0"] / step) + 75
        ax.plot(s[i0:i1 + 1], z[i0:i1 + 1], color=c, lw=3,
                label=f"E2{tag}: s {w['s0']:.0f}-{w['s0'] + 150:.0f}, mean {100 * w['mean']:+.1f} %, "
                      f"sd {100 * w['sd']:.1f} %, max curv {w['kmax']:.3f}")
    for jid, a, b, _ in builder.spans:
        ax.axvspan(a, b, color="orange", alpha=0.25)
        ax.text((a + b) / 2, max(z), f"J{jid}", ha="center", va="top", fontsize=7)
    ax.set(xlabel="loop distance s [m] (from road13_sec0_lane-1 start)", ylabel="z [m]",
           title="E2 candidates on the counter-clockwise loop (orange: junctions)")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)
