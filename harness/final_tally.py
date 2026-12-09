#!/usr/bin/env python3
"""Final-set tables: official success per set with a 95 % Clopper-Pearson interval, and ride quality.

  python3 harness/final_tally.py                       # the reference results of the report (12-07)
  python3 harness/final_tally.py --labels RUN_DIR/episodes_reviewed.csv --metrics RUN_DIR/episode_metrics.csv

--labels   one row per (config, arm) with set, scenario_id, config_id, arm, label: reference/final_20261207.csv,
           or the episodes_reviewed.csv that harness/review_episodes.py writes for a run of your own
--metrics  harness/episode_metrics.py output for the same episodes (optional; without it no ride table)
--samples  moving samples of the same episodes (episode_metrics.py --samples): pooled acceleration / braking table
--causes   failure-cause table (config, arm, cause, rear_or_side_traffic): failures grouped by cause
--fig      also draw success per set with the 95 % CI (PNG or PDF; needs matplotlib)
--reference the final set (default reference/final_20261207.csv): only its configs are counted, and the ones it
           labels EXCLUDED are left out of --labels too, so a fresh run without video review counts the same
           207 official configs

Official count (README "판정"): every config except the LOOP lap and the EXCLUDED ones. SIM_ERROR / STACK_FAIL
rows (server or stack failure, kept after the automatic reruns or set by video review) leave that arm's
denominator. Ride quality is the mean over the official configs that ended SUCCESS, per arm and over the
configs where both arms ended SUCCESS (paired), with the metric columns of harness/episode_metrics.py.
With two arms: exact McNemar test on the configs both arms count (two-sided, discordant pairs). Pooled ride
detail on the paired configs: accelerating / braking samples are smoothed a_long > +0.05 / < -0.05 m/s^2 among
the moving samples; shares, RMS and p95 over all samples together; jerk p95 of |jerk| in each phase; peak
deceleration per episode, split into the 21 lead emergency stops (G* D2, J54b) and the rest.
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
ARM_NAMES = {"A0v2": "sampling planner", "PF": "PlanT RL (sim_v13h)"}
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
    ap.add_argument("--samples", default=os.path.join(REF, "final_20261207_samples.csv.gz"))
    ap.add_argument("--causes", default=os.path.join(REF, "final_20261207_failure_causes.csv"))
    ap.add_argument("--fig", default="")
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
    lab = {(r["config_id"], r["arm"]): r["label"] for r in rows}
    if len(arms) == 2:
        pair = [c for c in {r["config_id"] for r in rows}
                if all(lab.get((c, a)) not in (None,) + NOT_COUNTED for a in arms)]
        b = sum(lab[(c, arms[0])] == "SUCCESS" and lab[(c, arms[1])] != "SUCCESS" for c in pair)
        c_ = sum(lab[(c, arms[0])] != "SUCCESS" and lab[(c, arms[1])] == "SUCCESS" for c in pair)
        print(f"\nMcNemar on {len(pair)} configs both arms count: only {arms[0]} {b}, only {arms[1]} {c_}, "
              f"exact two-sided p = {mcnemar(b, c_):.4g}")
    if args.causes and os.path.exists(args.causes):
        fails = {(r["config_id"], r["arm"]) for r in rows if r["label"] not in ("SUCCESS",) + NOT_COUNTED}
        causes = [r for r in csv.DictReader(open(args.causes)) if (r["config_id"], r["arm"]) in fails]
        if causes:
            print("\nfailures by cause (" + os.path.basename(args.causes) + ")")
            for arm in sorted({r["arm"] for r in causes}):
                mine = [r for r in causes if r["arm"] == arm]
                rear = [r for r in mine if r["rear_or_side_traffic"] == "yes"]
                print(f"  {arm}: {len(mine)} failures, traffic behind or beside the ego in {len(rear)}")
                for r in sorted(mine, key=lambda r: (r["rear_or_side_traffic"] != "yes", r["cause"], r["config_id"])):
                    tag = "rear/side" if r["rear_or_side_traffic"] == "yes" else "other"
                    print(f"    [{tag:9s}] {r['config_id'][:52]:52s} {r['cause']}")
            missing = sorted(fails - {(r["config_id"], r["arm"]) for r in causes})
            if missing:
                print(f"  no cause recorded for {len(missing)} failures")

    if args.fig:
        draw(args.fig, arms, cell)
    if not args.metrics or not os.path.exists(args.metrics):
        return
    met = {(r["config_id"], r["arm"]): r for r in csv.DictReader(open(args.metrics))}
    ok = {arm: {r["config_id"] for r in rows if r["arm"] == arm and r["label"] == "SUCCESS"} for arm in arms}
    print("\nride quality, mean over official SUCCESS (columns of harness/episode_metrics.py)")
    print(f"{'':24s}" + "".join(f" {k:>14s}" for k in RIDE) + "      n")
    for arm in arms:
        m = ride_means([met[(c, arm)] for c in sorted(ok[arm]) if (c, arm) in met])
        print(f"{arm:24s}" + "".join(f" {m[k]:>14}" for k in RIDE) + f" {m['n']:6d}")
    if len(arms) != 2:
        return
    both = sorted(ok[arms[0]] & ok[arms[1]])
    for arm in arms:
        sel = [met[(c, arm)] for c in both if (c, arm) in met]
        m = ride_means(sel)
        dec = [float(r["max_decel"]) for r in sel if r.get("max_decel") not in ("", None)]
        med = f"  max_decel median {statistics.median(dec):.2f}" if dec else ""
        print(f"{arm + ' (paired)':24s}" + "".join(f" {m[k]:>14}" for k in RIDE) + f" {m['n']:6d}{med}")
    if args.samples and os.path.exists(args.samples):
        ride_detail(args.samples, arms, both, met)


def mcnemar(b, c):
    """Exact two-sided McNemar p: binomial(b + c, 1/2) tail at min(b, c), doubled."""
    n = b + c
    if n == 0:
        return 1.0
    return min(1.0, 2 * sum(math.comb(n, i) for i in range(min(b, c) + 1)) / 2 ** n)


def lead_stop(cid):
    """The 21 lead emergency stops of the straight set: G* D2 and J54b."""
    return cid.startswith("J54b") or ("D2" in cid and cid.split("__")[0].startswith("G"))


def ride_detail(path, arms, both, met):
    import gzip
    want = set(both)
    smp = collections.defaultdict(list)
    with gzip.open(path, "rt") as h:
        for r in csv.DictReader(h):
            if r["config_id"] in want and r["arm"] in arms:
                smp[r["arm"]].append((float(r["a"]), float(r["jerk"])))

    def pct(xs, q):
        xs = sorted(xs)
        return xs[min(len(xs) - 1, int(q * len(xs)))] if xs else float("nan")

    def rms(xs):
        return math.sqrt(sum(x * x for x in xs) / len(xs)) if xs else float("nan")

    def per_ep(arm, key, cfgs, f):
        v = [float(met[(c, arm)][key]) for c in cfgs if met.get((c, arm), {}).get(key) not in ("", None)]
        return f(v) if v else float("nan")

    em = [c for c in both if lead_stop(c)]
    rest = [c for c in both if not lead_stop(c)]
    rows = [("mean speed [m/s]", lambda a, A: per_ep(a, "mean_speed", both, statistics.mean)),
            ("share of moving time accelerating", lambda a, A: sum(x > 0.05 for x, _ in A) / len(A)),
            ("share of moving time braking", lambda a, A: sum(x < -0.05 for x, _ in A) / len(A)),
            ("accel. RMS / p95 [m/s2]", lambda a, A: (rms([x for x, _ in A if x > 0.05]), pct([x for x, _ in A if x > 0.05], .95))),
            ("braking RMS / p5 [m/s2]", lambda a, A: (rms([x for x, _ in A if x < -0.05]), pct([x for x, _ in A if x < -0.05], .05))),
            ("jerk p95 accel. / braking [m/s3]", lambda a, A: (pct([abs(j) for x, j in A if x > 0.05], .95),
                                                               pct([abs(j) for x, j in A if x < -0.05], .95))),
            (f"peak decel. median, excl. {len(em)} lead stops", lambda a, A: per_ep(a, "max_decel", rest, statistics.median)),
            (f"peak decel. mean, {len(em)} lead stops", lambda a, A: per_ep(a, "max_decel", em, statistics.mean)),
            ("lateral accel. p95, median over episodes", lambda a, A: per_ep(a, "p95_abs_a_lat", both, statistics.median))]
    print(f"\nride detail on the {len(both)} paired configs (pooled moving samples, " + os.path.basename(path) + ")")
    print(f"{'':42s}" + "".join(f" {a:>14s}" for a in arms))
    for name, f in rows:
        cells = []
        for a in arms:
            v = f(a, smp[a])
            cells.append(" / ".join(f"{x:.2f}" for x in v) if isinstance(v, tuple) else
                         (f"{100 * v:.0f} %" if "share" in name else f"{v:.2f}"))
        print(f"{name:42s}" + "".join(f" {c:>14s}" for c in cells))


def draw(path, arms, cell):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    sets = [s for s in SETS if any(cell[(s, a)][1] for a in arms)]
    fig, ax = plt.subplots(figsize=(3.5, 2.2), dpi=200)
    w = 0.8 / len(arms)
    colors = ["#4c72b0", "#dd8452", "#55a868"]
    for i, a in enumerate(arms):
        xs, ys, lo, hi = [], [], [], []
        for k, s in enumerate(sets):
            succ, n = cell[(s, a)]
            if not n:
                continue
            l, h = clopper_pearson(succ, n)
            p = 100 * succ / n
            xs.append(k + (i - (len(arms) - 1) / 2) * w)
            ys.append(p); lo.append(p - l); hi.append(h - p)
        ax.bar(xs, ys, w * 0.9, color=colors[i % 3], label=ARM_NAMES.get(a, a))
        ax.errorbar(xs, ys, yerr=[lo, hi], fmt="none", ecolor="k", elinewidth=0.6, capsize=1.5)
    ax.axhline(90.6, color="r", lw=0.7, ls="--", label="gate 90.6 %")
    short = {"straight": "Straight", "junction": "Junction", "pedestrian": "Ped.", "junction_pedestrian": "Jct.+ped.",
             "bus_stop": "Bus stop"}
    ax.set_xticks(range(len(sets)))
    ax.set_xticklabels([f"{short[s]}\n(n={max(cell[(s, a)][1] for a in arms)})" for s in sets], fontsize=6)
    ax.set_ylabel("strict success [%]", fontsize=7)
    ax.set_ylim(40, 101)
    ax.tick_params(axis="y", labelsize=6)
    ax.legend(fontsize=5.5, loc="lower center", bbox_to_anchor=(0.5, 1.0), ncol=3, frameon=False)
    fig.tight_layout()
    fig.savefig(path)
    print(f"figure -> {path}")


if __name__ == "__main__":
    main()
