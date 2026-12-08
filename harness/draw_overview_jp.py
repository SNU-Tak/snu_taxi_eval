#!/usr/bin/env python3
"""Overview of the junction-crosswalk set: oncoming platoon + waiting pedestrian (no CARLA server).

  python3 draw_overview_jp.py [--configs configs/jp_v33_v1.csv]
                              [--out scenarios/junction_pedestrian/figs/overview_jp.png]

Per site (JP17 crosswalk 04 right after J17, JP74 crosswalk 07 at the J74 entry): the ego segment,
the crosswalk the pedestrian uses, the three oncoming cars' start points, and the configs (gap_s:
how long before the ego the last car passes the crosswalk).
"""

from __future__ import annotations

import argparse
import csv
import json
import os

import yaml

import overview_common as oc
import scenario_geom as sg

SCEN = os.path.join(sg.SCEN, "junction_pedestrian")
STYLE = {"JP17": ("#2ca02c", (150, -40)), "JP74": ("#ff7f0e", (60, -110))}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--configs", default=os.path.join(sg.CONFIGS, "jp_v33_v1.csv"))
    ap.add_argument("--out", default=os.path.join(SCEN, "figs", "overview_jp.png"))
    a = ap.parse_args()
    cfg = list(csv.DictReader(open(a.configs)))
    fig, ax, geo, extent = oc.base_map()
    sids = list(dict.fromkeys(r["scenario_id"] for r in cfg))           # JP17, JP74 (v1) or JP74f (v2, 12-07)
    for sid in sids:
        color, (dx, dy) = STYLE[sid.rstrip("f")]
        sc = yaml.safe_load(open(os.path.join(SCEN, f"{sid}.yaml")))
        seg = sc["segment"]["loop_s"]
        oc.segment(ax, geo, seg["start"], seg["end_line"], color)
        cars = [x for x in sc["actors"] if x["id"].startswith("cross_onc")]
        ped = next(x for x in sc["actors"] if x["id"].startswith("ped"))
        for car in cars:
            ax.plot(car["spawn"]["x"], car["spawn"]["y"], "s", ms=8, color=color, mec="k", zorder=10)
        path = ped.get("path", [])
        if path:
            ax.plot([p["x"] for p in path], [p["y"] for p in path], color="k", lw=2.0, zorder=10)
        cp = ped["release"]["conflict_point"]
        ax.plot(cp["x"], cp["y"], "*", ms=14, color=color, mec="k", zorder=11)
        rows = [r for r in cfg if r["scenario_id"] == sid]
        gaps = sorted((json.loads(r["params_json"])["gap_s"] for r in rows), reverse=True)
        text = (f"{sid}: {sc['notes'][0]}\n{sc['notes'][1]}\n"
                f"{len(cars)} oncoming cars, 2 s apart, 6 m/s\n"
                "pedestrian waits on the far curb until the last car passed\n"
                "last car passes " + "/".join(f"{g:g}" for g in gaps) + " s before the ego\n"
                "-> pedestrian time-to-ego ~ gap - 5.1 s; "
                f"{len(rows)} configs")
        if sid.endswith("f"):
            text += ("\n(JP74f: walker waits 1.5 m further back and also waits\n"
                     "until the ego is gap - 5.1 s away; replaces JP74)")
        oc.label(ax, text, (cp["x"], cp["y"]), (cp["x"] + dx, cp["y"] + dy), color)
    ax.plot([], [], "s", color="#999999", mec="k", label="oncoming car start")
    ax.plot([], [], "*", color="#999999", mec="k", ms=12, label="pedestrian / ego conflict point")
    ax.plot([], [], color="k", lw=2, label="pedestrian path")
    oc.finish(fig, ax, extent,
              "Junction crosswalk scenarios (oncoming platoon + waiting pedestrian): map v3.3, "
              f"ego cruise 20 km/h\n{len(cfg)} configs", a.out)


if __name__ == "__main__":
    main()
