#!/usr/bin/env python3
"""episodes.csv -> tables (SCRIPT_GUIDELINE section 8).

  python3 aggregate.py RUN_DIR [--out RUN_DIR/aggregate]

Sample = repeat 0 of each config (user overnight instruction 2026-11-17); later repeats only
measure noise (share of configs whose success/failure changes between repeats).
SIM_ERROR and STACK_FAIL stay in the denominator and are shown separately. For a re-run
(SIM_ERROR, rerun_count) the last row of a (config, arm, repeat) counts.
Outputs: summary.md, by_family_arm.csv, mcnemar.csv, failures.csv, noise.csv.
"""

import argparse
import csv
import json
import math
import os
from collections import defaultdict

LABELS = ("SUCCESS", "COLLISION", "OFFROAD", "ROUTE", "TIMEOUT", "STACK_FAIL", "SIM_ERROR")


def group(label):
    return "COLLISION" if label.startswith("COLLISION") else label


def binom_cdf(k, n, p):
    if p <= 0:
        return 1.0
    if p >= 1:
        return 0.0 if k < n else 1.0
    return sum(math.comb(n, i) * p ** i * (1 - p) ** (n - i) for i in range(k + 1))


def cp_bounds(k, n, alpha=0.05):
    """One-sided 95 % Clopper-Pearson lower and upper bounds of a proportion."""
    if n == 0:
        return float("nan"), float("nan")

    def solve(f, target):
        lo, hi = 0.0, 1.0
        for _ in range(60):
            mid = (lo + hi) / 2
            if f(mid) > target:
                lo = mid
            else:
                hi = mid
        return (lo + hi) / 2
    upper = 1.0 if k == n else solve(lambda p: binom_cdf(k, n, p), alpha)
    lower = 0.0 if k == 0 else 1.0 - solve(lambda q: binom_cdf(n - k, n, q), alpha)
    return lower, upper


def mcnemar_exact(b, c):
    n = b + c
    if n == 0:
        return 1.0
    k = min(b, c)
    return min(1.0, 2 * binom_cdf(k, n, 0.5))


def load(run_dir):
    rows = {}
    for r in csv.DictReader(open(os.path.join(run_dir, "episodes.csv"))):
        rows[(r["config_id"], r["arm"], int(r["repeat_idx"]))] = r     # last row wins
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run_dir")
    ap.add_argument("--out", default=None)
    args = ap.parse_args()
    out = args.out or os.path.join(args.run_dir, "aggregate")
    os.makedirs(out, exist_ok=True)
    rows = load(args.run_dir)
    arms = sorted({k[1] for k in rows}, key=lambda a: {"A2": 0, "A1": 1, "A0": 2}.get(a, 9))
    r0 = {k: v for k, v in rows.items() if k[2] == 0}

    table = []
    fams = sorted({v["family"] for v in r0.values()}) + ["all"]
    for fam in fams:
        for arm in arms:
            sel = [v for k, v in r0.items() if k[1] == arm and (fam == "all" or v["family"] == fam)]
            n = len(sel)
            k = sum(v["label"] == "SUCCESS" for v in sel)
            lo, hi = cp_bounds(k, n)
            counts = defaultdict(int)
            for v in sel:
                counts[group(v["label"])] += 1
            table.append(dict(family=fam, arm=arm, k=k, n=n,
                              rate=round(k / n, 3) if n else "", cp_lower_95=round(lo, 3)
                              if n else "", cp_upper_95=round(hi, 3) if n else "",
                              **{l: counts.get(l, 0) for l in LABELS}))
    with open(os.path.join(out, "by_family_arm.csv"), "w", newline="") as h:
        w = csv.DictWriter(h, fieldnames=list(table[0]))
        w.writeheader()
        w.writerows(table)

    pairs = []
    mc_rows = []
    for a, b in (("A2", "A1"), ("A2", "A0")):
        if a not in arms or b not in arms:
            continue
        cfgs = sorted({k[0] for k in r0 if (k[0], a, 0) in r0 and (k[0], b, 0) in r0})
        only_a = [c for c in cfgs if r0[(c, a, 0)]["label"] == "SUCCESS"
                  and r0[(c, b, 0)]["label"] != "SUCCESS"]
        only_b = [c for c in cfgs if r0[(c, b, 0)]["label"] == "SUCCESS"
                  and r0[(c, a, 0)]["label"] != "SUCCESS"]
        p = mcnemar_exact(len(only_a), len(only_b))
        pairs.append(dict(pair=f"{a} vs {b}", matched=len(cfgs), only_first=len(only_a),
                          only_second=len(only_b), p_exact=round(p, 4)))
        for c in only_a:
            mc_rows.append(dict(pair=f"{a} vs {b}", config=c, success=a,
                                other_label=r0[(c, b, 0)]["label"]))
        for c in only_b:
            mc_rows.append(dict(pair=f"{a} vs {b}", config=c, success=b,
                                other_label=r0[(c, a, 0)]["label"]))
    with open(os.path.join(out, "mcnemar.csv"), "w", newline="") as h:
        w = csv.DictWriter(h, fieldnames=["pair", "config", "success", "other_label"])
        w.writeheader()
        w.writerows(mc_rows)

    noise = []
    by_ca = defaultdict(list)
    for k, v in rows.items():
        by_ca[(k[0], k[1])].append((k[2], v["label"]))
    for arm in arms:
        multi = [(c, sorted(v)) for (c, a), v in by_ca.items() if a == arm and len(v) > 1]
        changed = [c for c, v in multi if len({l == "SUCCESS" for _, l in v}) > 1]
        noise.append(dict(arm=arm, configs_with_repeats=len(multi), outcome_changed=len(changed),
                          share=round(len(changed) / len(multi), 3) if multi else "",
                          changed_configs=" ".join(changed)))
    with open(os.path.join(out, "noise.csv"), "w", newline="") as h:
        w = csv.DictWriter(h, fieldnames=list(noise[0]) if noise else ["arm"])
        w.writeheader()
        w.writerows(noise)

    fails = []
    for k, v in sorted(rows.items()):
        if v["label"] == "SUCCESS":
            continue
        ep = os.path.join(args.run_dir, v["episode_id"])
        place = ""
        trace = os.path.join(ep, "trace.csv")
        if os.path.exists(trace):
            last = None
            for last in csv.DictReader(open(trace)):
                pass
            if last:
                place = f"({float(last['x']):.1f}, {float(last['y']):.1f})"
        fails.append(dict(config=k[0], arm=k[1], repeat=k[2], label=v["label"],
                          t_end_sim=v["t_end_sim"], duration_s=v["duration_s"], place=place,
                          recorder=os.path.join(ep, "recording.log"), notes=v["notes"][:160]))
    with open(os.path.join(out, "failures.csv"), "w", newline="") as h:
        w = csv.DictWriter(h, fieldnames=["config", "arm", "repeat", "label", "t_end_sim",
                                          "duration_s", "place", "recorder", "notes"])
        w.writeheader()
        w.writerows(fails)

    with open(os.path.join(out, "summary.md"), "w") as h:
        h.write(f"# Aggregate of {args.run_dir}\n\nSample = repeat 0 per config; SIM_ERROR and "
                "STACK_FAIL stay in the denominator.\n\n")
        h.write("| family | arm | k/n | rate | CP lower 95 | CP upper 95 | " +
                " | ".join(LABELS) + " |\n|" + "---|" * (6 + len(LABELS)) + "\n")
        for t in table:
            h.write(f"| {t['family']} | {t['arm']} | {t['k']}/{t['n']} | {t['rate']} | "
                    f"{t['cp_lower_95']} | {t['cp_upper_95']} | " +
                    " | ".join(str(t[l]) for l in LABELS) + " |\n")
        h.write("\n## McNemar (exact, matched configs, repeat 0)\n\n| pair | matched | only first "
                "succeeds | only second succeeds | p |\n|---|---|---|---|---|\n")
        for p in pairs:
            h.write(f"| {p['pair']} | {p['matched']} | {p['only_first']} | {p['only_second']} | "
                    f"{p['p_exact']} |\n")
        h.write("\n## Repeat noise (share of configs whose success/failure changed)\n\n| arm | "
                "configs with repeats | changed | share |\n|---|---|---|---|\n")
        for n in noise:
            h.write(f"| {n['arm']} | {n['configs_with_repeats']} | {n['outcome_changed']} | "
                    f"{n['share']} |\n")
        h.write(f"\nFailures: {len(fails)} rows in failures.csv (with recorder paths).\n")
    print(open(os.path.join(out, "summary.md")).read())


if __name__ == "__main__":
    main()


def ext_table(run_dir):
    """test_ext: per junction and v_o, success by arm along dt; J2 variants listed (not gated)."""
    rows = load(run_dir)
    arms = sorted({k[1] for k in rows}, key=lambda a: {"A2": 0, "A1": 1, "A0": 2}.get(a, 9))
    lines = ["| junction | v_o | dt | " + " | ".join(arms) + " | actual dt (" + "/".join(arms) + ") |",
             "|---|---|---|" + "---|" * len(arms) + "---|"]
    j1 = sorted({(k[0].split("__")[0], json.loads(v["params_json"]).get("v_o"),
                  json.loads(v["params_json"]).get("dt"), k[0]) for k, v in rows.items()
                 if "_J1" in k[0]}, key=lambda t: (t[0], t[1], t[2]))
    for sid, vo, dtv, cid in j1:
        cells = [("✓" if rows.get((cid, a, 0), {}).get("label") == "SUCCESS" else
                  rows.get((cid, a, 0), {}).get("label", "–")) for a in arms]
        acts = [str(rows.get((cid, a, 0), {}).get("dt_actual_s", "")) or "–" for a in arms]
        lines.append(f"| {sid.replace('ext_', '')} | {vo:g} | {dtv:+g} | " + " | ".join(cells)
                     + " | " + " / ".join(acts) + " |")
    lines += ["", "| J2 variant | " + " | ".join(arms) + " |", "|---|" + "---|" * len(arms)]
    for cid in sorted({k[0] for k in rows if "_J2" in k[0]}):
        lines.append(f"| {cid.replace('ext_', '')} | " + " | ".join(
            rows.get((cid, a, 0), {}).get("label", "–") for a in arms) + " |")
    return "\n".join(lines)


if __name__ == "__main__" and os.environ.get("EXT_TABLE"):
    print(ext_table(os.environ["EXT_TABLE"]))
