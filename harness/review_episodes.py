#!/usr/bin/env python3
"""Episode review table for the statistics: box-contact flags from the traces + manual labels.

  review_episodes.py RUN_DIR

RUN_DIR holds one folder per set (each with episodes.csv and episode folders), e.g.
results/full_sampling_20261201. Writes RUN_DIR/episodes_reviewed.csv, one row per (config, arm,
repeat) final row, with
  label         the label used for the statistics: the judge's, unless RUN_DIR/manual_labels.csv
                gives one (decided from the video, user 2026-12-01). EXCLUDED = not in the official
                statistics, RERUN = the judge's label was wrong and the episode must run again.
  judge_label   the label the judge gave
  contact_flag  first box contact (gap <= judge_rules contact_gap_m for contact_s) after t0: a
                collision the ego sensor may have missed, or nothing (mirrors). Never a label by
                itself; check the video (episode_video).
  review_note   the manual_labels.csv note
manual_labels.csv: config_id,arm,label,note (arm empty = every arm).
Official statistics: every final row except EXCLUDED and the LOOP lap (scenario LOOP, a long
drive kept as a demo, not a test case). The same (config, arm, repeat) in two set folders counts
once: the folder later in name order wins (e.g. a re-run folder bus_stop_nospec after bus_stop).
Prints the official counts per set and in total, the excluded rows and the contact flags.
"""
import argparse
import collections
import csv
import glob
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import judge_rules as R  # noqa: E402

LIM = R.Limits()


def first_contact(trace, t0, t_end):
    """(elapsed s, actor id, type) of the first box contact held for contact_s, else None."""
    held, prev = R.HeldFor(), None
    for r in trace:
        t = float(r["sim_t"])
        if t < t0 or t > t_end + 1e-6:
            continue
        d = r["nearest_dist"]
        touching = d != "" and float(d) <= LIM.contact_gap_m
        aid = r["nearest_actor_id"] if touching else None
        if aid != prev:
            held, prev = R.HeldFor(), aid       # a different actor starts a new streak
        if held.reached(touching, t, 0.05, LIM.contact_s):
            return round(t - t0, 2), aid, r.get("nearest_type", "")
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run_dir")
    ap.add_argument("--ref", default="",
                    help="reference table (reference/final_20261207.csv: both final arms, matched per arm; a one-arm "
                         "table such as reference/sampling_A0v2_20261204.csv is matched by config): print every "
                         "config whose official label differs from it")
    ap.add_argument("--ref-judge", action="store_true",
                    help="with --ref: compare the judge's labels on both sides (a re-run has no video review yet)")
    ap.add_argument("--write-ref", default="",
                    help="also write this run's official labels as a reference table to this path")
    args = ap.parse_args()
    manual = {}
    path = os.path.join(args.run_dir, "manual_labels.csv")
    if os.path.exists(path):
        for m in csv.DictReader(open(path)):
            manual[(m["config_id"], m["arm"])] = m
    out = {}
    for ep_csv in sorted(glob.glob(os.path.join(args.run_dir, "*", "episodes.csv"))):
        set_name = os.path.basename(os.path.dirname(ep_csv))
        last = {}
        for r in csv.DictReader(open(ep_csv)):
            last[(r["config_id"], r["arm"], r["repeat_idx"])] = r
        for r in last.values():
            row = {"set": set_name, "scenario_id": r["scenario_id"], "config_id": r["config_id"], "arm": r["arm"],
                   "repeat_idx": r["repeat_idx"], "episode_id": r["episode_id"],
                   "judge_label": r["label"], "label": r["label"], "contact_flag": "",
                   "review_note": "", "late": r.get("late", "")}
            d = os.path.join(os.path.dirname(ep_csv), r["episode_id"])
            try:
                trace = list(csv.DictReader(open(os.path.join(d, "trace.csv"))))
                events = json.load(open(os.path.join(d, "events.json")))
                t0 = next((e["sim_t"] for e in events if e["event"] == "t0"), None)
                t_end = next((e["sim_t"] for e in events if e["event"] == "verdict"),
                             float(trace[-1]["sim_t"]) if trace else 0.0)
                hit = first_contact(trace, t0, t_end) if t0 is not None else None
                if hit:
                    row["contact_flag"] = f"box contact with {hit[2] or 'actor ' + hit[1]} at {hit[0]:.2f} s"
            except (OSError, StopIteration):
                pass
            m = manual.get((r["config_id"], r["arm"])) or manual.get((r["config_id"], ""))
            if m:
                row["label"], row["review_note"] = m["label"], m["note"]
            out[(r["config_id"], r["arm"], r["repeat_idx"])] = row
    out = list(out.values())
    with open(os.path.join(args.run_dir, "episodes_reviewed.csv"), "w", newline="") as handle:
        w = csv.DictWriter(handle, fieldnames=list(out[0].keys()))
        w.writeheader()
        w.writerows(out)
    official = [r for r in out if r["label"] != "EXCLUDED" and r["scenario_id"] != "LOOP"]
    for arm in sorted({r["arm"] for r in out}):
        mine = [r for r in official if r["arm"] == arm]
        ok = sum(r["label"] == "SUCCESS" for r in mine)
        print(f"arm {arm}: official SUCCESS {ok}/{len(mine)}")
        for set_name in sorted({r["set"] for r in mine}):
            rows = [r for r in mine if r["set"] == set_name]
            print(f"  {set_name}: {sum(r['label'] == 'SUCCESS' for r in rows)}/{len(rows)}",
                  dict(collections.Counter(r["label"] for r in rows if r["label"] != "SUCCESS")))
    print(f"{len(out)} episodes; official {len(official)}:",
          dict(collections.Counter(r["label"] for r in official)))
    for r in out:
        if r["label"] == "EXCLUDED" or r["scenario_id"] == "LOOP":
            print("  not official:", r["set"], r["config_id"][:60], r["arm"], r["judge_label"], "->", r["label"],
                  "|", r["review_note"])
    ref_cols = ["set", "scenario_id", "config_id", "arm", "label", "judge_label", "review_note"]
    if args.write_ref:
        with open(args.write_ref, "w", newline="") as handle:
            w = csv.DictWriter(handle, fieldnames=ref_cols, extrasaction="ignore")
            w.writeheader()
            w.writerows(sorted(out, key=lambda r: (r["set"], r["config_id"], r["arm"])))
    if args.ref:
        # a reference with several arms (reference/final_20261207.csv) is matched per (config, arm); a one-arm
        # reference (sampling_A0v2_20261204.csv) is matched by config, so any arm can be held against it
        ref_rows = list(csv.DictReader(open(args.ref)))
        ref_arms = sorted({r["arm"] for r in ref_rows})
        by_arm = {(r["config_id"], r["arm"]): r for r in ref_rows}
        by_cfg = {r["config_id"]: r for r in ref_rows} if len(ref_arms) == 1 else {}
        print(f"vs {os.path.basename(args.ref)} (arm {ref_arms}):")
        for r in sorted(out, key=lambda r: (r["set"], r["config_id"], r["arm"])):
            o = by_arm.get((r["config_id"], r["arm"])) or by_cfg.get(r["config_id"])
            if o is None:
                print("  not in the reference:", r["config_id"])
            else:
                col = "judge_label" if args.ref_judge else "label"
                if o[col] != r[col]:
                    print(f"  {r['set']:20s} {r['config_id'][:60]:60s} {o[col]} -> {r[col]} ({r['arm']})")
    for r in out:
        if r["contact_flag"]:
            print("  flag:", r["set"], r["config_id"][:60], r["judge_label"], "->", r["label"], "|", r["contact_flag"])


if __name__ == "__main__":
    main()
