#!/usr/bin/env python3
"""Per-episode driving metrics from trace.csv (20 Hz): the ride-quality columns of the final tables.

  python3 harness/episode_metrics.py OUT.csv RUN_DIR[:SET,SET] [RUN_DIR[:SET] ...] [--samples SAMPLES.csv.gz]

--samples also writes every moving sample (config_id, arm, smoothed a_long, its jerk): the pooled acceleration /
braking statistics of harness/final_tally.py need the samples, not per-episode summaries
(reference: reference/final_20261207_samples.csv.gz).

One row per (config, arm): the last row of each set's episodes.csv. harness/final_tally.py averages
these columns over the official configs that ended SUCCESS (reference: reference/final_20261207_metrics.csv).

Window: t0 to the verdict time. Accelerations are CARLA's, averaged over 0.25 s (judge_rules.Comfort).
Acceleration statistics use "moving" samples only: v >= 0.5 m/s and not within 1.0 s after the ego
was last below 0.3 m/s. Every standing start lurches (the zoox gear engages late: a single 4 m/s^2
sample at 0.6 m/s with a 0.22 throttle), which is the vehicle model, not the planner.

Columns per episode
  mean_speed        progress / duration [m/s] (whole episode, judge values)
  mean_abs_a_long   mean |a_long| over moving samples [m/s^2]
  rms_a_long        RMS a_long over moving samples
  mean_decel        mean a_long over moving samples with a_long < -0.3 (braking) [m/s^2, negative]
  max_decel         most negative a_long over moving samples
  max_accel         largest a_long over moving samples
  p95_abs_a_lat     95th percentile |a_lat| over moving samples
  hard_brake_s      time with a_long < -3.0 while moving [s]
  min_gap           smallest box gap to any actor in the window [m]
  min_gap_walker    same, walkers only
  v_at_min_walker   ego speed when the walker gap was smallest [m/s]
  min_lead_ttc      scripted lead vehicle only (D2 / J2): smallest gap / closing speed [s]
"""
import csv
import glob
import json
import math
import os
import sys

WINDOW = 0.25
SKIP_START = 0.0
LAUNCH_S = 1.0     # after the ego was last below STILL
STILL = 0.3
MOVING = 0.5


def smooth(t, x):
    out, s, tot = [], 0, 0.0
    for k in range(len(t)):
        tot += x[k]
        while t[s] <= t[k] - WINDOW:
            tot -= x[s]
            s += 1
        out.append(tot / (k - s + 1))
    return out


def fnum(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def episode(ep_dir, row):
    try:
        events = json.load(open(os.path.join(ep_dir, "events.json")))
        trace = list(csv.DictReader(open(os.path.join(ep_dir, "trace.csv"))))
    except OSError:
        return None
    t0 = next((e["sim_t"] for e in events if e["event"] == "t0"), None)
    t_end = next((e["sim_t"] for e in events if e["event"] == "verdict"), None)
    if t0 is None or not trace:
        return None
    t_end = t_end if t_end is not None else float(trace[-1]["sim_t"])
    t = [float(r["sim_t"]) for r in trace]
    al = smooth(t, [float(r["a_long"] or 0) for r in trace])
    at = smooth(t, [float(r["a_lat"] or 0) for r in trace])
    idx = [k for k in range(len(t)) if t0 + SKIP_START <= t[k] <= t_end]
    v = [float(r["v"] or 0) for r in trace]
    last_still, launch = -1e9, []
    for k in range(len(t)):
        if v[k] < STILL:
            last_still = t[k]
        launch.append(t[k] - last_still < LAUNCH_S)
    mov = [k for k in idx if v[k] >= MOVING and not launch[k]]
    dt = 0.05
    res = {}
    if mov:
        a = [al[k] for k in mov]
        res["mean_abs_a_long"] = sum(abs(x) for x in a) / len(a)
        res["rms_a_long"] = math.sqrt(sum(x * x for x in a) / len(a))
        br = [x for x in a if x < -0.3]
        res["mean_decel"] = sum(br) / len(br) if br else 0.0
        lat = sorted(abs(at[k]) for k in mov)
        res["p95_abs_a_lat"] = lat[min(len(lat) - 1, int(0.95 * len(lat)))]
        res["hard_brake_s"] = sum(dt for x in a if x < -3.0)
    if mov:
        res["max_decel"] = min(al[k] for k in mov)
        res["max_accel"] = max(al[k] for k in mov)
    gaps = [(fnum(trace[k]["nearest_dist"]), k) for k in idx if fnum(trace[k]["nearest_dist"]) is not None]
    if gaps:
        res["min_gap"] = min(gaps)[0]
    wg = [(fnum(trace[k]["nearest_dist"]), k) for k in idx
          if fnum(trace[k]["nearest_dist"]) is not None and "walker" in (trace[k]["nearest_type"] or "")]
    if wg:
        g, k = min(wg)
        res["min_gap_walker"] = g
        res["v_at_min_walker"] = float(trace[k]["v"] or 0)
    lt = [fnum(trace[k]["lead_ttc"]) for k in idx if fnum(trace[k].get("lead_ttc")) is not None]
    if lt:
        res["min_lead_ttc"] = min(lt)
    d, p = fnum(row.get("duration_s")), fnum(row.get("progress_m"))
    res["mean_speed"] = p / d if d and p is not None else None
    return res


def moving_samples(ep_dir):
    """[(a_long, jerk)] of the moving samples in the judged window, the same samples episode() averages over.
    a_long is smoothed over 0.25 s; jerk is its time derivative (20 Hz)."""
    try:
        events = json.load(open(os.path.join(ep_dir, "events.json")))
        trace = list(csv.DictReader(open(os.path.join(ep_dir, "trace.csv"))))
    except OSError:
        return []
    t0 = next((e["sim_t"] for e in events if e["event"] == "t0"), None)
    if t0 is None or not trace:
        return []
    t_end = next((e["sim_t"] for e in events if e["event"] == "verdict"), float(trace[-1]["sim_t"]))
    t = [float(r["sim_t"]) for r in trace]
    v = [float(r["v"] or 0) for r in trace]
    al = smooth(t, [float(r["a_long"] or 0) for r in trace])
    jk = [0.0] + [(al[k] - al[k - 1]) / max(t[k] - t[k - 1], 1e-3) for k in range(1, len(t))]
    last_still, out = -1e9, []
    for k in range(len(t)):
        if v[k] < STILL:
            last_still = t[k]
        if t0 + SKIP_START <= t[k] <= t_end and v[k] >= MOVING and t[k] - last_still >= LAUNCH_S:
            out.append((al[k], jk[k]))
    return out


def write_samples(path, items):
    """items: [(config_id, arm, ep_dir)] -> gzip CSV config_id,arm,a,jerk (full precision: percentiles sit on exact values)."""
    import gzip
    n = 0
    with gzip.open(path, "wt", newline="") as h:
        w = csv.writer(h)
        w.writerow(["config_id", "arm", "a", "jerk"])
        for cid, arm, d in items:
            for a, j in moving_samples(d):
                w.writerow([cid, arm, repr(a), repr(j)])
                n += 1
    return n


COLS = ["mean_speed", "mean_abs_a_long", "rms_a_long", "mean_decel", "max_decel", "max_accel",
        "p95_abs_a_lat", "hard_brake_s", "min_gap", "min_gap_walker", "v_at_min_walker", "min_lead_ttc"]


def main():
    argv = sys.argv[1:]
    samples = None
    if "--samples" in argv:
        i = argv.index("--samples")
        samples = argv[i + 1]
        del argv[i:i + 2]
    out_path, specs = argv[0], argv[1:]
    out, items = [], []
    for spec in specs:
        run, _, sets = spec.partition(":")
        set_dirs = [os.path.join(run, s) for s in sets.split(",")] if sets else \
            sorted(os.path.dirname(p) for p in glob.glob(os.path.join(run, "*", "episodes.csv")))
        for sd in set_dirs:
            last = {}
            for r in csv.DictReader(open(os.path.join(sd, "episodes.csv"))):
                last[(r["config_id"], r["arm"])] = r
            for r in last.values():
                m = episode(os.path.join(sd, r["episode_id"]), r)
                if m is None:
                    continue
                items.append((r["config_id"], r["arm"], os.path.join(sd, r["episode_id"])))
                row = {"run": os.path.basename(run.rstrip("/")), "set": os.path.basename(sd),
                       "scenario_id": r["scenario_id"], "config_id": r["config_id"], "arm": r["arm"],
                       "label": r["label"], "duration_s": r["duration_s"]}
                row.update({c: ("" if m.get(c) is None else round(m[c], 3)) for c in COLS})
                out.append(row)
    with open(out_path, "w", newline="") as h:
        w = csv.DictWriter(h, fieldnames=list(out[0].keys()))
        w.writeheader()
        w.writerows(out)
    print(f"{len(out)} episodes -> {out_path}")
    if samples:
        print(f"{write_samples(samples, items)} moving samples -> {samples}")


if __name__ == "__main__":
    main()
