#!/usr/bin/env python3
"""J17 and J54 junction tests on the v3.3 map (user 2026-11-30).

  python3 make_configs_jct_v33.py  -> scenarios/junction/ (YAML + parked/ copied from
                                      eval/scenarios/candidates), configs/jct_v33_v6.csv + .sha256 (test, held included),
                                      configs/jct_v33_v6_held.csv (the held ones alone),
                                      configs/jct_v33_v6_excluded.json (every pair left out, with category)
                                      (v1 files from the first run stay as they were)

Source: candidates J17 / J54 (never selected before) and the 11-17 validation J67 / J74, copied as is.
J1 pairs: feasibility (release delay >= 0) is read at the tested ego cruise V_EGO_NOM only (plan A,
user 2026-11-30). Pairs arriving after the ego are excluded (no interaction) or, for a faster merging
opponent that can only reach the ego from behind, held; held pairs stay runnable in <set>_held.csv.
J2 gets a long stop-go (LONG_STOP_S) the ego has to overtake. Every pair left out is listed with its
category in the excluded json.
Repeats are not in this file: run_batch --repeat-count runs the whole list again.
"""

import csv
import glob
import hashlib
import itertools
import json
import os
import shutil

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, ".."))
TERM = os.path.normpath(os.path.join(REPO, "..", ".."))
# sources of the scenario YAMLs: the pre-repo eval tree (term_project/eval, kept as it was). When it
# is not there the YAMLs already in scenarios/junction are used as they are.
SRC = os.path.join(TERM, "eval", "scenarios", "candidates")       # J17, J54 (never selected before)
SRC_SELECTED = os.path.join(TERM, "eval", "scenarios")             # J67, J74 (the 11-17 validation set)
DST = os.path.join(REPO, "scenarios", "junction")
CFG = os.path.join(REPO, "configs")
SET = "jct_v33"
ORDER_SEED = 20261130
VERSION = "v6"             # v1 first list, v2 + long stop, v3 + rear rule, v4 test / held split,
                           # v5 + J67 / J74 and feasibility at the tested ego speed only,
                           # v6 the held pairs back in the test list (user 2026-12-01; all kept on disk)
HELD_IN_TEST = True        # v6: held pairs are tested too (still listed in <set>_held.csv)
LONG_STOP_S = 20.0         # stop-go lead held long enough that the ego must overtake
V_EGO_NOM = 5.56           # tested ego cruise [m/s]: sampling v_nom = 20 km/h (an RL arm may move to 20 km/h too).
                           # Feasibility uses only this row of each timing table (user 2026-11-30, plan A).
# J1 (dt, v_o) pairs, decided by the user 2026-11-30. "held" = kept runnable in <set>_held.csv but
# not in the test list (may come back); "excluded" = not runnable or no interaction.
REAR = ("held", "opponent faster than the ego and arriving after it: it can only reach the ego from "
        "behind; neither planner handles traffic behind (sampling drops it, PlanT's projection looks "
        "ahead only)")
AFTER_EGO = ("excluded", "opponent arriving after the ego (merge: slower than the ego; crossing: any "
             "speed): the ego has passed, no interaction")
INFEASIBLE = ("excluded", "infeasible in timing table (release before t0)")
USER_PAIRS = {             # (scenario, dt, v_o) -> (category, reason)
    ("J54_J1", 0.0, 6.0): ("held", "side-by-side merge: the merging car projects just behind the ego "
                                   "and the sampling planner drops it as traffic behind (planner.py "
                                   "classify); kept for a later planner fix"),
}
IDS = tuple(f"J{j}_J{k}" for j in (17, 54, 67, 74) for k in (0, 1, 2))
COLS = ("config_id", "set", "order", "scenario_id", "family", "params_json", "scenario_sha256")


def sha(path):
    with open(path, "rb") as handle:
        return hashlib.sha256(handle.read()).hexdigest()


def main():
    os.makedirs(os.path.join(DST, "parked"), exist_ok=True)
    rows, excluded, held = [], [], []
    for sid in IDS:
        src = SRC_SELECTED if sid[:3] in ("J67", "J74") else SRC
        dst_yaml = os.path.join(DST, sid + ".yaml")
        if os.path.exists(os.path.join(src, sid + ".yaml")):
            shutil.copyfile(os.path.join(src, sid + ".yaml"), dst_yaml)
        if os.path.exists(os.path.join(src, "parked", sid + ".csv")):
            shutil.copyfile(os.path.join(src, "parked", sid + ".csv"),
                            os.path.join(DST, "parked", sid + ".csv"))
        digest = sha(dst_yaml)
        sc = yaml.safe_load(open(dst_yaml))
        if sid.endswith("_J0"):
            combos = [("", {})]
        elif sid.endswith("_J2"):
            combos = [(f"lead_mode={m}", {"lead_mode": m}) for m in sc["grid"]["lead_mode"]]
            # v2 (user 2026-11-30): a long stop the ego has to overtake (stop_s in director.py)
            combos.append((f"lead_mode=stopgo,stop_s={LONG_STOP_S:g}",
                           {"lead_mode": "stopgo", "stop_s": LONG_STOP_S}))
        else:
            combos = []
            bad = {(t["dt"], t["v_o"]) for t in sc["timing"]
                   if not t["feasible"] and abs(t["v_e"] - V_EGO_NOM) < 1e-6}
            kind = sc["actors"][0]["release"]["conflict_kind"]          # merge / crossing
            for dt, v_o in itertools.product(sc["grid"]["dt"], sc["grid"]["v_o"]):
                if (dt, v_o) in bad:
                    cat = INFEASIBLE
                elif (sid, dt, v_o) in USER_PAIRS:
                    cat = USER_PAIRS[(sid, dt, v_o)]
                elif dt > 0 and kind == "merge" and v_o > V_EGO_NOM:
                    cat = REAR
                elif dt > 0:
                    cat = AFTER_EGO
                else:
                    cat = None
                tag = f"dt={dt:g},v_o={v_o:g}"
                if cat is None:
                    combos.append((tag, {"dt": dt, "v_o": v_o}))
                    continue
                entry = {"scenario_id": sid, "dt": dt, "v_o": v_o, "category": cat[0], "reason": cat[1]}
                excluded.append(entry)
                if cat[0] == "held" and HELD_IN_TEST:
                    combos.append((tag, {"dt": dt, "v_o": v_o}))
                if cat[0] == "held":
                    held.append(dict(config_id=f"{sid}__{tag}", set=f"{SET}_held", order=0,
                                     scenario_id=sid, family=sc["family"],
                                     params_json=json.dumps({"dt": dt, "v_o": v_o}, sort_keys=True),
                                     scenario_sha256=digest))
        for tag, params in combos:
            cid = sid if not tag else f"{sid}__{tag}"
            rows.append(dict(config_id=cid, set=SET, scenario_id=sid, family=sc["family"],
                             params_json=json.dumps(params, sort_keys=True), scenario_sha256=digest))
    order = list(range(len(rows)))
    import random
    random.Random(ORDER_SEED).shuffle(order)
    for pos, i in enumerate(order):
        rows[i]["order"] = pos
    rows.sort(key=lambda r: r["order"])
    path = os.path.join(CFG, f"{SET}_{VERSION}.csv")
    with open(path, "w", newline="") as handle:
        w = csv.DictWriter(handle, fieldnames=COLS)
        w.writeheader()
        w.writerows(rows)
    digest = sha(path)
    with open(path + ".sha256", "w") as handle:
        handle.write(f"{digest}  {os.path.basename(path)}\n")
    with open(os.path.join(CFG, f"{SET}_{VERSION}_excluded.json"), "w") as handle:
        json.dump(excluded, handle, indent=2)
    for k, r in enumerate(held):
        r["order"] = k
    hpath = os.path.join(CFG, f"{SET}_{VERSION}_held.csv")
    with open(hpath, "w", newline="") as handle:
        w = csv.DictWriter(handle, fieldnames=COLS)
        w.writeheader()
        w.writerows(held)
    print(f"{path}: {len(rows)} test configs, sha256 {digest}")
    for r in rows:
        print(f"  {r['order']:>2} {r['config_id']}")
    print(f"{hpath}: {len(held)} held configs (set {SET}_held, runnable later)")
    for r in held:
        print(f"  - {r['config_id']}")
    print("J1 pairs not in the test list:")
    for e in excluded:
        print(f"  [{e['category']}] {e['scenario_id']} dt={e['dt']:g} v_o={e['v_o']:g}")

if __name__ == "__main__":
    main()
