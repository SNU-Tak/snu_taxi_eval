#!/usr/bin/env python3
"""Lead emergency stop on the flat J54 stretch (user 2026-12-07): a TTC test, in the official straight set from v5.

  python3 build_j54_brake.py   -> scenarios/straight/J54b.yaml (+ parked/J54b.csv, figs/J54b.png),
                                  configs/j54_brake_v1.csv (J54b only), configs/straight_v33_v5.csv (v4 + J54b)

The straight set's D2 runs on slopes (G0 -25 %, G8 +19 %) where grade changes how close the ego gets; G4 / G4c
(through J54) brake before the junction. J54b brakes on the flat road after J54 (grade -0.4 %): the J54 segment of
the junction set (loop s 647.5-791.8, straight through J54), no parked cars, a lead 12 m ahead (2 s at 6 m/s) that
stops at loop s 764.2 (the J54_J2 stop point, road 7, past the junction) at 4 / 6 / 8 m/s^2 (8 ~ a full brake),
stands 1 s, then pulls away at 3 m/s^2 up to 7 m/s (director lead_brake then_accel_mps2, 12-07). Following at its
own gap behind a 5 m/s lead (the lead starts when the ego has moved 1 m, stage.arm_ego_s) the ego's time to the
stopped lead drops to ~1-2 s, so the ego has to brake hard too. Judged in general mode like the straight set. The right side is sidewalk all along, so a
cut-in from a parking lane is not possible here.
"""
import csv
import hashlib
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import build_general as BG                                 # noqa: E402
import build_scenarios as BS                               # noqa: E402
import scenario_geom as sg                                 # noqa: E402
from build_plus_v1 import draw_general, write_empty_parked, write_yaml   # noqa: E402

SID = "J54b"
S0, S1 = 647.5, 791.8          # the J54 junction-set segment (J54_J1 / J54_J2)
S_BRAKE = 764.2                # J54_J2 lead stop point (road 7, past the junction 717-752)
DECEL = (4.0, 6.0, 8.0)           # 12-07 user: + 4 m/s^2 (the D2 maximum), and into the official straight set
STOP_S, V_THEN, A_THEN = 1.0, 7.0, 3.0
V_LEAD = 5.0                   # a bit below the ego's 20 km/h cruise, so the ego has closed to its own gap at the brake
ARM_AFTER_M = 1.0              # the lead waits off stage until the ego has moved this far (stage.arm_ego_s, 12-05):
                               # 12-07 try 1 started it 0.5 s after the first tick, ~4 s before the ego moved, and
                               # it was 40-45 m ahead (7.5 s) at the brake - no braking for either planner
STR_DIR = os.path.join(sg.SCEN, "straight")


def main():
    b = BG.GeneralBuilder()
    notes = [f"J54 stretch, loop s {S0:g}-{S1:g} (the junction set's J54 segment), grade -0.4 %",
             f"12-07 extra (user): TTC test - lead emergency stop on a flat road (4 / 6 / 8 m/s^2), stands {STOP_S:g} s, "
             f"then {A_THEN:g} m/s^2 to {V_THEN:g} m/s; no parked cars; brake point loop s {S_BRAKE:g} "
             "(J54_J2 stop point, past the junction); in the official straight set from straight_v33_v5 (user 12-07)"]
    sc = b.frame_general(SID, S0, S1, notes)
    g = b.g
    ego_half = sg.DIMS[BS.EGO_BP][0] / 2
    lead_half = sg.DIMS[BG.LEAD_BP][0] / 2
    gap = BG.HEADWAY_S * BG.V_LEAD          # 12 m bumper gap at the spawn
    lx, ly, lyaw = g.point_at(S0 + ego_half + gap + lead_half)
    bx, by, _ = g.point_at(S_BRAKE)
    sc["actors"] = [{
        "id": "lead1", "blueprint": BG.LEAD_BP, "variants": ["D2"],
        "spawn": BS.pose(lx, ly, lyaw), "path": "ego route (same lane)",
        "bumper_gap_to_ego_m": gap, "release": {"type": "lead_brake", "start_after_s": 0.5},
        "stage": {"arm_ego_s": round(S0 + ARM_AFTER_M, 1)},
        "target_speed_mps": V_LEAD, "accel_mps2": 1.5,
        "brake": {"at_center_loop_s": S_BRAKE, "point": {"x": round(bx, 3), "y": round(by, 3)},
                  "decel_mps2": "${decel}", "stop_s": STOP_S,
                  "then_target_speed_mps": V_THEN, "then_accel_mps2": A_THEN}}]
    sc["check_only"] = False
    sc["variants"] = ["D2"]
    sc["variant_grid"] = {"D2": {"decel": list(DECEL)}}
    sc["repeats_by_variant"] = {"D2": 1}
    sc["parked"] = f"parked/{SID}.csv"
    sc["parked_slots"] = {"filled": 0, "note": "no parked cars"}
    write_empty_parked(b, SID, STR_DIR, sc["parked"])
    path = os.path.join(STR_DIR, f"{SID}.yaml")
    write_yaml(path, sc, "lead emergency stop on the flat J54 stretch (TTC test)")
    draw_general(b, sc, [], os.path.join(STR_DIR, "figs", f"{SID}.png"),
                 f"{SID}: {sc['segment']['length_m']} m, lead emergency stop " + " / ".join(f"{d:g}" for d in DECEL) + " m/s^2 at loop s "
                 f"{S_BRAKE:g}, stands {STOP_S:g} s, then {A_THEN:g} m/s^2 to {V_THEN:g} m/s; no parked cars")
    digest = hashlib.sha256(open(path, "rb").read()).hexdigest()
    rows = [dict(config_id=f"{SID}__D2__decel={d:g}", set="j54_brake", order=k, scenario_id=SID, family="G",
                 params_json=json.dumps({"decel": d, "variant": "D2"}, sort_keys=True), scenario_sha256=digest,
                 repeats=1, check_only=False) for k, d in enumerate(DECEL)]
    out = os.path.join(sg.CONFIGS, "j54_brake_v1.csv")
    with open(out, "w", newline="") as h:
        w = csv.DictWriter(h, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    open(out + ".sha256", "w").write(hashlib.sha256(open(out, "rb").read()).hexdigest() + "  j54_brake_v1.csv\n")
    # official straight set v5 = v4 + the J54b rows (user 12-07), same CRLF csv layout as build_final_sets.py
    v4 = os.path.join(sg.CONFIGS, "straight_v33_v4.csv")
    old = list(csv.DictReader(open(v4, newline="")))
    fields = list(old[0].keys())
    n0 = max(int(r["order"]) for r in old) + 1
    new = [dict(r, set="straight_v33", order=n0 + k) for k, r in enumerate(rows)]
    v5 = os.path.join(sg.CONFIGS, "straight_v33_v5.csv")
    with open(v5, "w", newline="") as h:
        w = csv.DictWriter(h, fieldnames=fields, extrasaction="ignore")
        w.writeheader()
        w.writerows(old + new)
    open(v5 + ".sha256", "w").write(hashlib.sha256(open(v5, "rb").read()).hexdigest() + "  straight_v33_v5.csv\n")
    print(path, digest[:12], out, v5, len(old) + len(new))


if __name__ == "__main__":
    main()
