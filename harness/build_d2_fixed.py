#!/usr/bin/env python3
"""Lead-brake (D2) cases fixed so that the ego is really behind the lead when it brakes, and the set trimmed (user
2026-12-07). Writes the final set v6 configs.

  python3 build_d2_fixed.py -> scenarios/straight/{G0cf,G4cf,G5cf,G8f,G8cf}.yaml (+ parked/, figs/),
                               configs/straight_v33_v7.csv, configs/bus_v33_v3.csv (v6 = v7 without G0c/G4c/G5c D2)

Why: in every D2 run so far the lead started 0.5 s after the first tick, ~4 s before the ego moved, at 6 m/s (faster
than the ego's 5.56 m/s cruise): at the brake it was 31-39 m ahead (G8: 18-26 m), so the ego met a lead that had
already stopped far away and never had to brake hard. The fixed copies (suffix f) use the J54b recipe:
  - the lead waits off stage until the ego has moved 1 m (stage.arm_ego_s), then starts 12 m ahead,
  - it drives at 5 m/s (a bit below the ego), so the ego has closed to its own following gap at the brake,
  - brake point, decel, 3 s stand and the restart (6 m/s, 1.5 m/s^2) are the D2 values.
User's choices (12-07):
  G0, G4, G5   D2 without parked cars only (a collision test): G0cf / G4cf / G5cf, decel 2 / 4; G0/G4/G5 D2 with parked
               cars leave the set; the old G0c/G4c/G5c D2 stay as "lead stops far ahead" cases (v7, like G6)
  G6           kept as it was (G6 D2 2/4, G6c D2 2/4; old runs, to explain the far-lead problem)
  G7           D2 out of the set (G7 D2 2/4, G7c D2 2/4)
  G8           the hardest decel (4) out because of the +16..+28 % grade; G8f / G8cf at decel 2 (with / without parked)
Bus stop departure (<stop>d): the least demanding timing, gap 12 s, leaves the set (9 -> 6).
"""
import copy
import csv
import hashlib
import json
import os
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import build_general as BG                                 # noqa: E402
import scenario_geom as sg                                 # noqa: E402
from build_plus_v1 import draw_general, load_rows, write_yaml   # noqa: E402

STR_DIR = os.path.join(sg.SCEN, "straight")
FIXED = {"G0c": [2.0, 4.0], "G4c": [2.0, 4.0], "G5c": [2.0, 4.0], "G8": [2.0], "G8c": [2.0]}
V_LEAD, ARM_AFTER_M = 5.0, 1.0
DROP_STRAIGHT = {"G0", "G4", "G5", "G7", "G7c", "G8", "G8c"}   # their D2 rows (others of G7/G8 stay)
# 12-07 (later, user): the old G0c / G4c / G5c D2 2/4 stay in the set as "lead stops far ahead" cases (like G6), so
# the PlanT denominator stays above 200 -> straight_v33_v7 (v6 had them out)


def sha(path):
    return hashlib.sha256(open(path, "rb").read()).hexdigest()


def fixed(b, gid, decels):
    sc = yaml.safe_load(open(os.path.join(STR_DIR, f"{gid}.yaml")))
    new = copy.deepcopy(sc)
    new["id"] = f"{gid}f"
    lead = copy.deepcopy(next(a for a in sc["actors"] if "D2" in a.get("variants", [])))
    lead["stage"] = {"arm_ego_s": round(sc["segment"]["loop_s"]["start"] + ARM_AFTER_M, 1)}
    lead["target_speed_mps"] = V_LEAD
    new["actors"] = [lead]
    new["variants"] = ["D2"]
    new["variant_grid"] = {"D2": {"decel": list(decels)}}
    new["repeats_by_variant"] = {"D2": 1}
    for k in ("oncoming",):
        new.pop(k, None)
    new["notes"] = list(sc.get("notes", [])) + [
        f"12-07 fixed D2 (user): the lead starts when the ego has moved {ARM_AFTER_M:g} m (stage.arm_ego_s) and drives "
        f"at {V_LEAD:g} m/s, so the ego follows at its own gap when the lead brakes (the {gid} lead was 31-39 m / "
        "18-26 m (G8) ahead at the brake); decel " + " / ".join(f"{d:g}" for d in decels) + " m/s^2"]
    new["parked"] = f"parked/{new['id']}.csv"
    src = os.path.join(STR_DIR, sc["parked"])
    with open(src) as h_in, open(os.path.join(STR_DIR, new["parked"]), "w") as h_out:
        h_out.write(h_in.read())
    path = os.path.join(STR_DIR, f"{new['id']}.yaml")
    write_yaml(path, new, "D2 with the lead behind-synchronised to the ego (12-07)")
    rows = load_rows(src)
    draw_general(b, new, rows, os.path.join(STR_DIR, "figs", f"{new['id']}.png"),
                 f"{new['id']}: {new['segment']['length_m']} m, D2 fixed: lead {V_LEAD:g} m/s from the ego's start, "
                 "brakes at " + " / ".join(f"{d:g}" for d in decels) + " m/s^2, 3 s, goes"
                 + ("" if rows else "; no parked cars"))
    return new, sha(path)


def write_csv(name, rows, fields):
    out = os.path.join(sg.CONFIGS, name)
    with open(out, "w", newline="") as h:
        w = csv.DictWriter(h, fieldnames=fields, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)
    open(out + ".sha256", "w").write(sha(out) + f"  {name}\n")
    return out


def main():
    b = BG.GeneralBuilder()
    v5 = list(csv.DictReader(open(os.path.join(sg.CONFIGS, "straight_v33_v5.csv"), newline="")))
    fields = list(v5[0].keys())
    keep = [r for r in v5 if not (r["scenario_id"] in DROP_STRAIGHT and json.loads(r["params_json"]).get("variant") == "D2")]
    order = max(int(r["order"]) for r in v5) + 1
    new_rows = []
    for gid, decels in FIXED.items():
        sc, digest = fixed(b, gid, decels)
        for d in decels:
            new_rows.append(dict(config_id=f"{sc['id']}__D2__decel={d:g}", set="straight_v33", order=order,
                                 scenario_id=sc["id"], family="G",
                                 params_json=json.dumps({"decel": d, "variant": "D2"}, sort_keys=True),
                                 scenario_sha256=digest, repeats=1, check_only=False))
            order += 1
    write_csv("straight_v33_v7.csv", keep + new_rows, fields)
    # fixed D2 only (for running them alone)
    write_csv("d2_fixed_v1.csv", [dict(r, set="d2_fixed") for r in new_rows], fields)
    bus = list(csv.DictReader(open(os.path.join(sg.CONFIGS, "bus_v33_v2.csv"), newline="")))
    bfields = list(bus[0].keys())
    bkeep = [r for r in bus if not (r["scenario_id"].endswith("d") and json.loads(r["params_json"]).get("gap_s") == 12.0)]
    write_csv("bus_v33_v3.csv", bkeep, bfields)
    print(f"straight v7: {len(keep)} kept + {len(new_rows)} fixed = {len(keep) + len(new_rows)}; "
          f"bus v3: {len(bkeep)} (from {len(bus)})")


if __name__ == "__main__":
    main()
