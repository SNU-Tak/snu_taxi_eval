#!/usr/bin/env python3
"""Supplementary "+" cases on top of the frozen eval v2 set (user 2026-12-05).

  python3 build_plus_v1.py   -> scenarios/straight/G{0,4,5,6,7,8}c.yaml (+ parked/, figs/),
                                scenarios/junction_pedestrian/JP74f.yaml (+ parked/, figs/),
                                configs/straight_plus_v1.csv, configs/jp_plus_v1.csv,
                                and the G0 / G4-G8 figure titles of the v2 set re-drawn (no D4)

The official v2 set (205 configs, sampling 200/202) stays as it is. These cases are reported next to
it as "+": the PlanT PPO runs were trained without them, so they are not mixed into the set statistics.

  (1) <G>c   D2 (lead car brakes at 2 / 4 m/s^2 to a stop, 3 s, goes again) with no parked cars,
             on G0 (-25 % downhill), G4, G5, G6, G7, G8 (+19 % uphill)                        12
  (2) JP74f  JP74 with the waiting walker moved 1.5 m back from the road edge. In every JP74 run so
             far (12, 12-01 .. 12-04) the first oncoming car, turning right out of J74, cut the corner
             (centre y ~582.7 at the crosswalk, lane centre 584.2) and knocked the waiting walker over
             (ragdoll, recorder 12-04 gap 7.5): the walker never crossed, so JP74 tested no walker.
             after_clear_m 4.5 -> 0.5: the walker starts when the last car's centre is 0.5 m past
             the crossing line and reaches the old waiting spot ~1.07 s later (car then ~6.9 m past,
             was 4.5 m), so the timing stays within ~0.4 s of the JP74 design. The first run (12-05)
             showed the ego standing for the oncoming cars while the walker crossed far ahead, so the
             walker also waits for the ego (after_and_ego, ttc_s = ped_ttc = gap_s - 5.1 s)         3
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
import draw_scenario                                       # noqa: E402
import scenario_geom as sg                                 # noqa: E402

STR_DIR = os.path.join(sg.SCEN, "straight")
JP_DIR = os.path.join(sg.SCEN, "junction_pedestrian")
CFG = sg.CONFIGS
G_IDS = ("G0", "G4", "G5", "G6", "G7", "G8")
DECEL = (2.0, 4.0)
JP_BACK_M = 1.5
JP_AFTER_CLEAR_M = 0.5
JP_TTC_OFFSET_S = 5.1        # build_jp_scenarios: walker at the ego lane edge gap_s - 5.1 s before the ego
FIELDS = ["config_id", "set", "order", "scenario_id", "family", "params_json", "scenario_sha256",
          "repeats", "check_only"]


def rnd(v, n=3):
    return round(float(v), n)


def sha(path):
    with open(path, "rb") as handle:
        return hashlib.sha256(handle.read()).hexdigest()


def write_yaml(path, sc, what):
    header = (f"# {sc['id']}: {what} (build_plus_v1.py, 2026-12-05). Map frame.\n"
              f"# xodr_sha256 {sc['map']['xodr_sha256']}\n# graph_sha256 {sc['map']['graph_sha256']}\n")
    with open(path, "w") as handle:
        handle.write(header)
        yaml.safe_dump(sc, handle, sort_keys=False, allow_unicode=True, width=110)


def write_empty_parked(b, sid, scen_dir, rel):
    with open(os.path.join(scen_dir, rel), "w", newline="") as handle:
        handle.write(f"# {sid} parked cars (none), map frame. xodr_sha256 {b.hashes['xodr_sha256']} "
                     f"graph_sha256 {b.hashes['graph_sha256']}\n")
        csv.DictWriter(handle, fieldnames=["x", "y", "yaw_deg", "lane_id", "blueprint"]).writeheader()


def load_rows(path):
    with open(path) as handle:
        return list(csv.DictReader(l for l in handle if not l.startswith("#")))


def draw_general(b, sc, rows, path, title):
    """Same drawing as build_general.finish (which also rewrites the YAML), with a given title."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    g = b.g
    ls = sc["segment"]["loop_s"]
    pts = g.route_points(ls["start"], ls["end_line"], 1.0)
    fig, ax = plt.subplots(figsize=(8, 8))
    xs, ys = [p[1] for p in pts], [p[2] for p in pts]
    pad = 30
    for lane in g.lanes.values():
        q = lane["points"]
        ax.plot([a[0] for a in q], [a[1] for a in q], color="#dddddd", lw=6, zorder=1)
    ax.plot(xs, ys, color="#1f77b4", lw=2, zorder=2, label="ego route")
    st, ln = sc["ego"]["start"], sc["segment"]["end_line"]
    ax.plot(st["x"], st["y"], "o", color="#1f77b4", ms=8, label="ego start")
    ax.plot(ln["x"], ln["y"], "s", color="red", ms=8, label="judge line")
    ax.plot([float(r["x"]) for r in rows], [float(r["y"]) for r in rows], "s", color="#888888",
            ms=4, label=f"parked ({len(rows)})")
    for a in sc["actors"]:
        if a["id"] == "lead1":
            ax.plot(a["spawn"]["x"], a["spawn"]["y"], "^", color="green", ms=8, label="D2 lead start")
            p = a["brake"]["point"]
            ax.plot(p["x"], p["y"], "x", color="green", ms=10, mew=2, label="D2 brake point")
        if a["id"] == "blocker1":
            ax.plot(a["spawn"]["x"], a["spawn"]["y"], "D", color="black", ms=9, label="D3 stopped car")
        if a["id"] == "oncoming1":
            for k, path_ in a["path_by_invade"].items():
                if float(k) in BG.INVADE_DEV:
                    continue
                ax.plot([q["x"] for q in path_], [q["y"] for q in path_], "--", lw=1,
                        label=f"D1 oncoming path ({k} m over)")
            c = a["release"]["conflict_point"]
            ax.plot(c["x"], c["y"], "*", color="purple", ms=12, label="D1 meeting point")
    ax.set_xlim(min(xs) - pad, max(xs) + pad)
    ax.set_ylim(min(ys) - pad, max(ys) + pad)
    ax.set_aspect("equal")
    ax.legend(fontsize=7, loc="best")
    ax.set_title(title)
    fig.tight_layout()
    fig.savefig(path, dpi=100)
    plt.close(fig)


# ── (0) v2 figure titles: the variants actually in straight_v33_v3 ───────────────

def fix_titles(b):
    used = {}
    for r in csv.DictReader(open(os.path.join(CFG, "straight_v33_v3.csv"))):
        used.setdefault(r["scenario_id"], set()).add(json.loads(r["params_json"])["variant"])
    order = ["base", "D1", "D2", "D3"]
    for gid in G_IDS:
        sc = yaml.safe_load(open(os.path.join(STR_DIR, f"{gid}.yaml")))
        rows = load_rows(os.path.join(STR_DIR, sc["parked"]))
        var = [v for v in order if v in used[gid]]
        draw_general(b, sc, rows, os.path.join(STR_DIR, "figs", f"{gid}.png"),
                     f"{gid}: {sc['segment']['length_m']} m, variants {', '.join(var)}")
        print(f"{gid}: figure title -> variants {var}")


# ── (1) D2 with no parked cars ────────────────────────────────────────────────

def clear_g(b, gid):
    sc = yaml.safe_load(open(os.path.join(STR_DIR, f"{gid}.yaml")))
    new = copy.deepcopy(sc)
    new["id"] = f"{gid}c"
    new["notes"] = list(sc.get("notes", [])) + [
        "12-05 (+ set): D2 with no parked cars (user: a lead car braking hard on an empty street); "
        "not in the v2 statistics, the PlanT PPO runs never saw it"]
    new["parked"] = f"parked/{gid}c.csv"
    new["actors"] = [a for a in sc["actors"] if "D2" in a.get("variants", [])]
    new["variants"] = ["D2"]
    new["variant_grid"] = {"D2": {"decel": list(DECEL)}}
    new["repeats_by_variant"] = {"D2": 1}
    new["parked_slots"] = {"filled": 0, "note": "no parked cars"}
    write_empty_parked(b, new["id"], STR_DIR, new["parked"])
    write_yaml(os.path.join(STR_DIR, f"{new['id']}.yaml"), new, "D2 without parked cars")
    draw_general(b, new, [], os.path.join(STR_DIR, "figs", f"{new['id']}.png"),
                 f"{new['id']}: {new['segment']['length_m']} m, D2 (lead brakes at 2 / 4 m/s^2), "
                 f"no parked cars")
    return new


# ── (2) JP74 with the walker out of the turning cars' sweep ───────────────────

def jp74_fixed(b):
    sc = yaml.safe_load(open(os.path.join(JP_DIR, "JP74.yaml")))
    new = copy.deepcopy(sc)
    new["id"] = "JP74f"
    ped = next(a for a in new["actors"] if a["id"] == "ped_left")
    p0, p1 = ped["path"][0], ped["path"][1]
    ux, uy = p1["x"] - p0["x"], p1["y"] - p0["y"]
    n = math.hypot(ux, uy)
    ux, uy = ux / n, uy / n
    start = {"x": rnd(p0["x"] - ux * JP_BACK_M), "y": rnd(p0["y"] - uy * JP_BACK_M)}
    ped["spawn"] = {**ped["spawn"], **start}
    ped["path"][0] = dict(start)
    rel = ped["release"]
    rel["lane_entry_dist_m"] = rnd(rel["lane_entry_dist_m"] + JP_BACK_M, 2)
    rel["after_clear_m"] = JP_AFTER_CLEAR_M
    rel["after_and_ego"] = True
    rel["ttc_s"] = "${ped_ttc}"
    new["notes"] = list(sc.get("notes", [])) + [
        f"12-05 (+ set) JP74f: walker waits {JP_BACK_M} m further back. In every JP74 run (12) the "
        "first oncoming car, turning right out of J74, passed the crosswalk with its centre at y ~582.7 "
        "(lane centre 584.2) and knocked the walker at y 581.72 over, so it never crossed",
        f"after_clear_m 4.5 -> {JP_AFTER_CLEAR_M}: the walker needs ~1.07 s for the extra "
        f"{JP_BACK_M} m, so it starts earlier and reaches the old spot ~0.4 s later than JP74 intended",
        "after_and_ego (12-05, first JP74f run): the ego stopped for the oncoming cars 45-55 m before the "
        "crosswalk in all 3 runs, so a walker right behind the last car crossed long before the ego came. "
        "The walker now also waits for the ego timing: it steps into the ego lane ped_ttc = gap_s - 5.1 s "
        "before the ego would arrive (the JP design, measured on JP17), and never before the last car passed"]
    new["parked"] = "parked/JP74f.csv"
    src = os.path.join(JP_DIR, sc["parked"])
    with open(src) as handle, open(os.path.join(JP_DIR, new["parked"]), "w") as out:
        out.write(handle.read().replace("JP74 ", "JP74f ", 1))
    write_yaml(os.path.join(JP_DIR, "JP74f.yaml"), new, "JP74, walker out of the turning cars' sweep")
    draw_scenario.draw(b, new, load_rows(os.path.join(JP_DIR, new["parked"])),
                       os.path.join(JP_DIR, "figs", "JP74f.png"))
    return new


# ── configs ───────────────────────────────────────────────────────────────────

def write_configs(name, rows):
    path = os.path.join(CFG, name)
    with open(path, "w", newline="") as handle:
        w = csv.DictWriter(handle, fieldnames=FIELDS)
        w.writeheader()
        w.writerows(rows)
    with open(path + ".sha256", "w") as handle:
        handle.write(f"{sha(path)}  {os.path.basename(path)}\n")
    print(f"{path}: {len(rows)} configs")


def main():
    b = BG.GeneralBuilder()
    fix_titles(b)
    rows = []
    for gid in G_IDS:
        sc = clear_g(b, gid)
        digest = sha(os.path.join(STR_DIR, f"{sc['id']}.yaml"))
        for d in DECEL:
            rows.append(dict(config_id=f"{sc['id']}__D2__decel={d:g}", set="straight_plus",
                             order=len(rows), scenario_id=sc["id"], family="G",
                             params_json=json.dumps({"decel": d, "variant": "D2"}, sort_keys=True),
                             scenario_sha256=digest, repeats=1, check_only=False))
    write_configs("straight_plus_v1.csv", rows)
    jp = jp74_fixed(b)
    digest = sha(os.path.join(JP_DIR, "JP74f.yaml"))
    rows = []
    for r in csv.DictReader(open(os.path.join(CFG, "jp_v33_v1.csv"))):
        if r["scenario_id"] != "JP74":
            continue
        rows.append(dict(config_id=r["config_id"].replace("JP74__", "JP74f__", 1), set="jp_plus",
                         order=len(rows), scenario_id=jp["id"], family=r["family"],
                         params_json=json.dumps({**json.loads(r["params_json"]), "ped_ttc": round(
                             json.loads(r["params_json"])["gap_s"] - JP_TTC_OFFSET_S, 1)}, sort_keys=True),
                         scenario_sha256=digest,
                         repeats=r.get("repeats") or 1, check_only=r.get("check_only") or False))
    write_configs("jp_plus_v1.csv", rows)


if __name__ == "__main__":
    main()
