#!/usr/bin/env python3
"""Challenge loop (user 2026-12-05): one CCW lap from bus stop 302 back to it, with eval scenarios
placed along the way.

  python3 build_challenge_v1.py  -> scenarios/challenge/CL1.yaml, parked/CL1.csv, routes/CL1.yaml,
                                    figs/CL1.png, configs/challenge_v1.csv

Not part of the v2 statistics (205 configs); a demo / stress run of the whole stack. Each event is
one existing scenario with one fixed configuration. Its actors, parked cars and release distances
are copied; release distances are moved from the scenario's start to the lap start (loop s). Actors
with a time-based trigger (lead_brake: start_after_s after the first tick) get a stage: they wait off
the map until the ego passes arm_ego_s (STAGE_BACK_M behind the actor's spawn), then are put back
and their clock starts (director.py stage, 12-05).

Parked cars: the LOOP list (no cars on the 301 stretch) outside the event segments, plus each event's
own list (dropped when within 3 m of a car already placed).
"""

import copy
import csv
import hashlib
import json
import math
import os
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import build_general as BG                                 # noqa: E402
import scenario_geom as sg                                 # noqa: E402
from director import resolve                              # noqa: E402

SID = "CL1"
OUT = os.path.join(sg.SCEN, "challenge")
STOP_302 = sg.BUS_STOPS["302"]
START_PAST_STOP_M = 5.0        # ego starts 5 m past the stop; the finish line is at the stop
STAGE_BACK_M = 36.0            # a staged lead appears when the ego is this far behind its spawn
                               # (about where the v2 D2 lead was when it braked, 12-05 report)
DEDUP_M = 5.2     # 12-07: 3.0 let a loop car and an event car sit 3.0-3.5 m apart (one on top of the other)
GOAL_PAST_M = 50.0
WAYPOINT_EVERY_M = 120.0

# (tag, scenario dir, scenario id, params) in route order
EVENTS = [
    ("E01", "pedestrian", "W200", {"ped_mode": "cross", "profile": "dash", "t_extra": 0.0,
                                   "timing": "conflict", "ttc": 1.0}),
    ("E02", "junction_pedestrian", "JP17", {"dt_0": -11.5, "dt_1": -9.5, "dt_2": -7.5, "gap_s": 7.5,
                                            "profile": "walk", "timing": "entry"}),
    ("E03", "junction", "J67_J1", {"dt": 0.0, "v_o": 6.0}),
    ("E04", "straight", "G4", {"variant": "D1", "invade_m": 0.3}),     # 12-07 user: 0.5 -> 0.3 (0.5 grazed the ego)
    ("E05", "junction_pedestrian", "JP74f", {"dt_0": -11.5, "dt_1": -9.5, "dt_2": -7.5, "gap_s": 7.5,
                                             "ped_ttc": 2.4, "profile": "walk", "timing": "entry"}),
    ("E06", "straight", "G5", {"variant": "D2", "decel": 4.0}),
    ("E07", "straight", "G6", {"variant": "D3"}),
    ("E08", "bus_stop", "Bpower", {"variant": "Bonc", "dt": -3.0, "dwell_s": 22.0, "t_extra": 0.0}),
    ("E09", "straight", "G7", {"variant": "D2", "decel": 2.0}),
    ("E10", "bus_stop", "Bicee", {"variant": "A", "p": 1.0, "shoulder": "dense_gap", "t_extra": 0.0}),
    ("E11", "pedestrian", "P302", {"variant": "right", "ped_mode": "cross", "profile": "dash",
                                   "t_extra": 0.0, "timing": "conflict", "ttc": 1.0}),
]
DESC = {
    "E01": "W200 jaywalker between parked cars, dash, at the conflict point 1.0 s before the ego",
    "E02": "JP17 J17 + crosswalk 04: 3 oncoming cars, then a walker, gap 7.5 s",
    "E03": "J67 side car, dt 0, 6 m/s",
    "E04": "G4 J54 curve: oncoming car 0.3 m over the centre line",
    "E05": "JP74f J74 entry crosswalk (left turn after it): 3 oncoming cars, walker, ped_ttc 2.4 s",
    "E06": "G5 lead car brakes at 4 m/s^2, stops 3 s",
    "E07": "G6 lead car stops in the lane for 120 s: overtake",
    "E08": "Bpower bus stopped in the lane (22 s) + oncoming car 3 s before the ego",
    "E09": "G7 lead car brakes at 2 m/s^2",
    "E10": "Bicee bus in the bay 1 m over the line, dense shoulder parking on the passing side, +19 % uphill",
    "E11": "P302 walker from the right, dash, 1.0 s before the ego, at the finish",
}


def rnd(v, n=3):
    return round(float(v), n)


def sha(path):
    with open(path, "rb") as handle:
        return hashlib.sha256(handle.read()).hexdigest()


def load_rows(path):
    with open(path) as handle:
        return list(csv.DictReader(l for l in handle if not l.startswith("#")))


DOCK_BEFORE_M = 1.0             # dock trigger: the ego centre this far (route) before the bay pose
DOCK_HOLD_S = 3.0
DOCK_CLEAR_BEHIND_M = 15.0


def main(sid=SID, events_in=EVENTS, desc=DESC, cfg_name="challenge_v1.csv", builder="build_challenge_v1.py",
         date="2026-12-05", segment=None, out=OUT, set_name="challenge", family="CL", extra=None,
         keep_clear=()):
    """An event with params dock=True (bus-stop departure, <stop>d) gets a harness dock at its ego
    start pose (director.py docks, 12-06) and its actors enter when the dock releases the ego."""
    SID, EVENTS, DESC = sid, events_in, desc
    b = BG.GeneralBuilder()
    g, L = b.g, b.g.L
    s_stop, _ = g.project(*STOP_302)
    s0 = s_stop + START_PAST_STOP_M
    s_line = s_stop + L
    if segment:                           # showcase (12-06): a stretch of the lap, not the whole lap
        s0, s_line = segment

    def wrap(s):                          # loop s -> challenge s (continuous from s0)
        return s if s >= s0 - 2.0 else s + L

    notes = [f"challenge loop ({builder}, {date}): start {START_PAST_STOP_M:g} m past "
             f"bus stop 302, finish line at the stop one lap later; not in the v2 statistics"]
    if segment:
        notes = [f"showcase ({builder}, {date}): loop s {s0:g}-{s_line:g}; not in the v2 statistics"]
    sc = BG.GeneralBuilder.frame_general(b, SID, s0, s_line, notes)
    if segment:
        sc["segment"]["t_max_extra_s"] = 60.0     # busy scenes: waiting for walkers is not a TIMEOUT
    roads, junctions = b.roads_between(0.0, L - 0.5) if not segment else b.roads_between(s0, s_line + 60.0)
    sc["segment"]["allowed_roads"] = roads
    sc["segment"]["allowed_junctions"] = junctions
    sc["variants"] = ["challenge"]
    sc["variant_grid"] = {"challenge": {}}
    sc["repeats_by_variant"] = {"challenge": 1}

    actors, own_rows, spans, events, docks = [], [], [], [], []
    for tag, sdir, sid, params in EVENTS:
        src = yaml.safe_load(open(os.path.join(sg.SCEN, sdir, f"{sid}.yaml")))
        st = src["segment"]["loop_s"]["start"]
        lo = wrap(st)
        hi = lo + (src["segment"]["loop_s"]["end_line"] - st)
        if params.get("dock"):
            lo -= DOCK_CLEAR_BEHIND_M     # no LOOP car may sit in the bay the ego is put into
        spans.append((lo, hi))
        rows = load_rows(os.path.join(sg.SCEN, sdir, src["parked"]))
        sh = (src.get("shoulder_parked") or {}).get(params.get("shoulder"))
        if sh:
            rows += load_rows(os.path.join(sg.SCEN, sdir, sh))
        own_rows += rows
        ids = {}
        ev_s = None
        if params.get("dock"):
            p = src["ego"]["start"]
            s_bay = wrap(g.project(p["x"], p["y"])[0])
            docks.append({"id": tag, "pose": {k: p[k] for k in ("x", "y", "yaw_deg")},
                          "trigger_ego_s": rnd(s_bay - DOCK_BEFORE_M, 1), "hold_s": DOCK_HOLD_S})
            ev_s = s_bay
        for a in src["actors"]:
            if "variants" in a and params.get("variant") not in a["variants"]:
                continue
            a = resolve(copy.deepcopy(a), params)
            a.pop("variants", None)
            if "spawn_by_invade" in a:
                key = f"{float(params['invade_m']):g}"
                a["spawn"] = a.pop("spawn_by_invade")[key]
                a["path"] = a.pop("path_by_invade")[key]
                a.pop("invade_m", None)
            if "spawn_by_p" in a:
                a["spawn"] = a.pop("spawn_by_p")[str(float(params["p"]))]
            ids[a["id"]] = f"{tag}_{a['id']}"
            a["id"] = ids[a["id"]]
            rel = a["release"]
            for key in ("ego_dist_start_to_conflict_m", "ego_dist_start_to_ref_m"):
                if key in rel:
                    rel[key] = rnd(wrap(st + rel[key]) - s0, 2)
                    ev_s = ev_s if ev_s is not None else s0 + rel[key]
            if rel["type"] == "lead_brake":
                a["brake"]["at_center_loop_s"] = rnd(wrap(a["brake"]["at_center_loop_s"]), 1)
                s_spawn = wrap(g.project(a["spawn"]["x"], a["spawn"]["y"])[0])
                a["stage"] = {"arm_ego_s": rnd(s_spawn - STAGE_BACK_M, 1)}
                ev_s = ev_s if ev_s is not None else a["brake"]["at_center_loop_s"]
            if params.get("dock"):
                a["stage"] = {"arm_on_dock": tag}
            if rel["type"] == "ego_t0" and "lead_mode" in params:
                a["lead_mode"] = params["lead_mode"]
            if rel["type"] in ("dwell", "none") and ev_s is None:
                ev_s = wrap(g.project(a["spawn"]["x"], a["spawn"]["y"])[0])
            a["challenge_event"] = tag
            a["retire"] = {"span_end_s": rnd(spans[-1][1], 1)}
            actors.append(a)
        for a in actors:                                 # after_actor names follow the prefix
            r = a["release"]
            if a.get("challenge_event") == tag and r.get("after_actor") in ids:
                r["after_actor"] = ids[r["after_actor"]]
        events.append({"tag": tag, "scenario": sid, "params": params, "desc": DESC[tag],
                       "event_s": rnd(ev_s, 1), "segment": [rnd(spans[-1][0], 1), rnd(spans[-1][1], 1)]})
    if extra:                                            # hand-built actors (showcase)
        x_actors, x_events = extra(b, g, wrap, s0)
        actors += x_actors
        events += x_events
        spans += [tuple(e["segment"]) for e in x_events]
    sc["actors"] = actors
    sc["challenge_events"] = events
    if docks:
        sc["docks"] = docks

    # parked cars: LOOP (no 301) outside the event segments + the events' own lists
    loop_rows = load_rows(os.path.join(sg.SCEN, "straight", "parked", "LOOP_no301.csv"))
    placed = []
    for r in loop_rows:
        s = wrap(g.project(float(r["x"]), float(r["y"]))[0])
        if segment and not (s0 - 20.0 <= s <= s_line + 60.0):
            continue
        if not any(lo <= s <= hi or lo <= s + L <= hi for lo, hi in spans):
            placed.append(r)
    dropped = 0
    for r in own_rows:
        if segment and not (s0 - 20.0 <= wrap(g.project(float(r["x"]), float(r["y"]))[0]) <= s_line + 60.0):
            continue
        if any(math.dist((float(r["x"]), float(r["y"])), (float(q["x"]), float(q["y"]))) < DEDUP_M
               for q in placed):
            dropped += 1
            continue
        placed.append(r)
    placed = [r for r in placed if not any(math.dist((float(r["x"]), float(r["y"])), (cx, cy)) < cr
                                           for cx, cy, cr in keep_clear)]
    OUT = out
    os.makedirs(os.path.join(OUT, "parked"), exist_ok=True)
    os.makedirs(os.path.join(OUT, "routes"), exist_ok=True)
    os.makedirs(os.path.join(OUT, "figs"), exist_ok=True)
    sc["parked"] = f"parked/{SID}.csv"
    with open(os.path.join(OUT, sc["parked"]), "w", newline="") as handle:
        handle.write(f"# {SID} parked cars, map frame. xodr_sha256 {b.hashes['xodr_sha256']} "
                     f"graph_sha256 {b.hashes['graph_sha256']}\n")
        w = csv.DictWriter(handle, fieldnames=["x", "y", "yaw_deg", "lane_id", "blueprint"],
                           extrasaction="ignore")
        w.writeheader()
        w.writerows(placed)
    sc["parked_slots"] = {"filled": len(placed), "note": f"LOOP_no301 outside the events + event lists, "
                                                          f"{dropped} duplicates within {DEDUP_M:g} m dropped"}

    # lap route: waypoints every ~120 m, never in a junction, last one past the line
    wps, s = [], s0 + WAYPOINT_EVERY_M
    while s < s_line + GOAL_PAST_M:
        ss = s
        while b.junction_in(ss - 15.0, ss + 15.0):
            ss += 5.0
        x, y, yaw = g.point_at(ss % L)
        wps.append({"name": f"s{ss % L:.0f}", "x": rnd(x), "y": rnd(y), "yaw_deg": rnd(math.degrees(yaw), 2)})
        s = ss + WAYPOINT_EVERY_M
    x, y, yaw = g.point_at((s_line + GOAL_PAST_M) % L)
    wps.append({"name": "finish", "x": rnd(x), "y": rnd(y), "yaw_deg": rnd(math.degrees(yaw), 2)})
    with open(os.path.join(OUT, "routes", f"{SID}.yaml"), "w") as h:
        yaml.safe_dump({"map_id": "snu_upper_eng_v1", "waypoints": wps}, h, sort_keys=False)
    sc["ego"]["lap_route"] = f"routes/{SID}.yaml"
    sc["ego"]["planner_goal"] = {k: wps[-1][k] for k in ("x", "y", "yaw_deg")}

    path = os.path.join(OUT, f"{SID}.yaml")
    with open(path, "w") as handle:
        handle.write(f"# {SID}: challenge loop ({builder}, {date}). Map frame.\n"
                     f"# xodr_sha256 {b.hashes['xodr_sha256']}\n# graph_sha256 {b.hashes['graph_sha256']}\n")
        yaml.safe_dump(sc, handle, sort_keys=False, allow_unicode=True, width=110)
    draw(b, sc, placed, events, os.path.join(OUT, "figs", f"{SID}.png"))
    cfg = os.path.join(sg.CONFIGS, cfg_name)
    with open(cfg, "w", newline="") as handle:
        w = csv.DictWriter(handle, fieldnames=["config_id", "set", "order", "scenario_id", "family",
                                               "params_json", "scenario_sha256", "repeats", "check_only"])
        w.writeheader()
        w.writerow(dict(config_id=f"{SID}__challenge", set=set_name, order=0, scenario_id=SID,
                        family=family, params_json=json.dumps({"variant": "challenge"}),
                        scenario_sha256=sha(path), repeats=1, check_only=False))
    with open(cfg + ".sha256", "w") as handle:
        handle.write(f"{sha(cfg)}  {os.path.basename(cfg)}\n")
    print(f"{SID}: s {s0:.1f} -> line {s_line:.1f} ({s_line - s0:.0f} m), {len(actors)} actors, "
          f"{len(placed)} parked ({dropped} dropped), {len(wps)} waypoints")
    for e in events:
        print(f"  {e['tag']} {e['scenario']:7s} event s {e['event_s']:7.1f}  {e['desc']}")


def draw(b, sc, rows, events, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    g = b.g
    fig, ax = plt.subplots(figsize=(11, 11))
    for lane in g.lanes.values():
        q = lane["points"]
        ax.plot([a[0] for a in q], [a[1] for a in q], color="#dddddd", lw=5, zorder=1)
    ls = sc["segment"]["loop_s"]
    pts = g.route_points(ls["start"], ls["end_line"], 2.0)
    ax.plot([p[1] for p in pts], [p[2] for p in pts], color="#1f77b4", lw=2, zorder=2, label="ego lap (CCW)")
    ax.plot([float(r["x"]) for r in rows], [float(r["y"]) for r in rows], "s", color="#999999", ms=2,
            zorder=3, label=f"parked ({len(rows)})")
    st, ln = sc["ego"]["start"], sc["segment"]["end_line"]
    ax.plot(st["x"], st["y"], "o", color="#1f77b4", ms=10, zorder=5, label="start (302 stop + 5 m)")
    ax.plot(ln["x"], ln["y"], "s", color="red", ms=9, zorder=5, label="finish line (302 stop)")
    cmap = plt.get_cmap("tab20")
    for k, e in enumerate(events):
        x, y, _ = g.point_at(e["event_s"] % g.L)
        ax.plot(x, y, "*", color=cmap(k), ms=16, mec="k", zorder=6)
        ax.annotate(f"{e['tag']} {e['scenario']}", (x, y), xytext=(8, 6), textcoords="offset points",
                    fontsize=9, weight="bold", zorder=7,
                    bbox=dict(boxstyle="round,pad=0.2", fc="white", ec=cmap(k), alpha=0.9))
    ax.set_aspect("equal")
    ax.set_xlabel("x [m] (map frame, east)")
    ax.set_ylabel("y [m] (north)")
    ax.legend(loc="lower right", fontsize=8)
    ax.set_title(f"{sc['id']} challenge loop: {sc['segment']['length_m']} m, {len(events)} events "
                 f"(start / finish at bus stop 302)", fontsize=11)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


if __name__ == "__main__":
    main()
