#!/usr/bin/env python3
"""Final-set tables: official success per set with a 95 % Clopper-Pearson interval, and ride quality.

  python3 harness/final_tally.py                       # the reference results of the report (12-07)
  python3 harness/final_tally.py --labels RUN_DIR/episodes_reviewed.csv --metrics RUN_DIR/episode_metrics.csv

--labels   one row per (config, arm) with set, scenario_id, config_id, arm, label: reference/final_20261207.csv,
           or the episodes_reviewed.csv that harness/review_episodes.py writes for a run of your own
--metrics  harness/episode_metrics.py output for the same episodes (optional; without it no ride table)
--reference the final set (default reference/final_20261207.csv): only its configs are counted, and the ones it
           labels EXCLUDED are left out of --labels too, so a fresh run without video review counts the same
           207 official configs

Official count (README "판정"): every config except the LOOP lap and the EXCLUDED ones. SIM_ERROR / STACK_FAIL
rows (server or stack failure, kept after the automatic reruns or set by video review) leave that arm's
denominator. Ride quality is the mean over the official configs that ended SUCCESS, per arm and over the
configs where both arms ended SUCCESS (paired), with the metric columns of harness/episode_metrics.py.
"""
import argparse
import collections
import csv
import math
import os
import statistics

HERE = os.path.dirname(os.path.abspath(__file__))
REF = os.path.join(HERE, "..", "reference")
SETS = ("straight", "junction", "pedestrian", "junction_pedestrian", "bus_stop")
NAMES = {"straight": "Straight / slope", "junction": "Junction", "pedestrian": "Pedestrian",
         "junction_pedestrian": "Junction + pedestrian", "bus_stop": "Bus stop"}
NOT_COUNTED = ("SIM_ERROR", "STACK_FAIL")
RIDE = ("mean_speed", "rms_a_long", "max_decel", "p95_abs_a_lat", "hard_brake_s")


def binom_tail(k, n, p):
    """P(X >= k) for X ~ Binomial(n, p)."""
    return sum(math.comb(n, i) * p ** i * (1 - p) ** (n - i) for i in range(k, n + 1))


def clopper_pearson(k, n, alpha=0.05):
    """Exact two-sided interval [%] for k successes in n."""
    def solve(f, target):
        lo, hi = 0.0, 1.0
        for _ in range(60):
            mid = (lo + hi) / 2
            lo, hi = (mid, hi) if f(mid) < target else (lo, mid)
        return (lo + hi) / 2
    lower = 0.0 if k == 0 else solve(lambda p: binom_tail(k, n, p), alpha / 2)
    upper = 1.0 if k == n else solve(lambda p: binom_tail(k + 1, n, p), 1 - alpha / 2)   # P(X <= k) = alpha / 2
    return 100 * lower, 100 * upper


def set_key(name):
    """Result folders may carry suffixes (bus_stop_nospec): map them to the five sets."""
    return max((s for s in SETS if name == s or name.startswith(s + "_")), key=len, default=name)


def official(rows, final=None, excluded=()):
    return [r for r in rows if r["scenario_id"] != "LOOP" and r["label"] != "EXCLUDED" and r["config_id"] not in excluded
            and (final is None or r["config_id"] in final)]


def ride_means(rows):
    out = {}
    for k in RIDE:
        v = [float(r[k]) for r in rows if r.get(k) not in ("", None)]
        out[k] = round(sum(v) / len(v), 3) if v else None
    out["n"] = len(rows)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--labels", default=os.path.join(REF, "final_20261207.csv"))
    ap.add_argument("--metrics", default=os.path.join(REF, "final_20261207_metrics.csv"))
    ap.add_argument("--reference", default=os.path.join(REF, "final_20261207.csv"))
    args = ap.parse_args()
    final, excluded = None, set()
    if args.reference:
        ref = list(csv.DictReader(open(args.reference)))
        final = {r["config_id"] for r in ref}
        excluded = {r["config_id"] for r in ref if r["label"] == "EXCLUDED"}
    rows = official(list(csv.DictReader(open(args.labels))), final, excluded)
    arms = sorted({r["arm"] for r in rows})
    cell = collections.defaultdict(lambda: [0, 0])         # (set, arm) -> [success, n]
    for r in rows:
        if r["label"] in NOT_COUNTED:
            continue
        c = cell[(set_key(r["set"]), r["arm"])]
        c[0] += r["label"] == "SUCCESS"
        c[1] += 1
    print(f"{'set':22s}" + "".join(f" {arm + ' success':>16s} {'95% CI':>12s}" for arm in arms))
    for s in SETS + ("total",):
        if s != "total" and not any(cell[(s, arm)][1] for arm in arms):
            continue                                       # a set this run did not include
        line = f"{NAMES.get(s, 'Total'):22s}"
        for arm in arms:
            k, n = (cell[(s, arm)] if s != "total" else
                    [sum(cell[(x, arm)][i] for x in SETS) for i in (0, 1)])
            lo, hi = clopper_pearson(k, n) if n else (0.0, 0.0)
            pct = f"({100 * k / n:.1f} %)" if n else ""
            line += f" {f'{k}/{n} {pct}':>16s} {f'{lo:.1f}-{hi:.1f}':>12s}"
        print(line)
    for arm in arms:
        out = collections.Counter(r["label"] for r in rows if r["arm"] == arm and r["label"] != "SUCCESS")
        if out:
            print(f"  {arm} not SUCCESS: {dict(out)}")

    if not args.metrics or not os.path.exists(args.metrics):
        return
    met = {(r["config_id"], r["arm"]): r for r in csv.DictReader(open(args.metrics))}
    ok = {arm: {r["config_id"] for r in rows if r["arm"] == arm and r["label"] == "SUCCESS"} for arm in arms}
    print("\nride quality, mean over official SUCCESS (columns of harness/episode_metrics.py)")
    print(f"{'':24s}" + "".join(f" {k:>14s}" for k in RIDE) + "      n")
    for arm in arms:
        m = ride_means([met[(c, arm)] for c in sorted(ok[arm]) if (c, arm) in met])
        print(f"{arm:24s}" + "".join(f" {m[k]:>14}" for k in RIDE) + f" {m['n']:6d}")
    if len(arms) == 2:
        both = sorted(ok[arms[0]] & ok[arms[1]])
        for arm in arms:
            sel = [met[(c, arm)] for c in both if (c, arm) in met]
            m = ride_means(sel)
            dec = [float(r["max_decel"]) for r in sel if r.get("max_decel") not in ("", None)]
            med = f"  max_decel median {statistics.median(dec):.2f}" if dec else ""
            print(f"{arm + ' (paired)':24s}" + "".join(f" {m[k]:>14}" for k in RIDE) + f" {m['n']:6d}{med}")


if __name__ == "__main__":
    main()
