#!/usr/bin/env python3
"""Final official configs (user 2026-12-07): fold the + set into the official sets.

  python3 harness/build_final_sets.py
    configs/jp_v33_v2.csv       = jp_v33_v1 with the 3 JP74 rows replaced by JP74f (same order slots)
    configs/straight_v33_v4.csv = straight_v33_v3 + the 12 G*c D2 rows of straight_plus_v1 (orders after v3)
  each with a .sha256 file. Inputs are not changed; the set names stay jp_v33 / straight_v33.

JP74f is the fixed JP74 (the waiting walker was knocked over by the first oncoming car in JP74, so it
never crossed). G*c is D2 (lead brakes at 2 / 4 m/s^2) without parked cars. Official count after this:
205 - 3 + 3 + 12 = 217 configs (214 without LOOP and the 2 EXCLUDED pedestrian configs).
"""
import csv
import hashlib
import os

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CFG = os.path.join(REPO, "configs")


def read(name):
    with open(os.path.join(CFG, name)) as h:
        r = csv.DictReader(h)
        return r.fieldnames, list(r)


def write(name, fields, rows):
    path = os.path.join(CFG, name)
    with open(path, "w", newline="") as h:
        w = csv.DictWriter(h, fieldnames=fields, extrasaction="ignore")   # CRLF like the other configs; jp v1 has no repeats/check_only (defaults 1 / False)
        w.writeheader()
        w.writerows(rows)
    digest = hashlib.sha256(open(path, "rb").read()).hexdigest()
    with open(path + ".sha256", "w") as h:
        h.write(f"{digest}  {name}\n")
    print(f"{name}: {len(rows)} configs, sha256 {digest[:16]}")


def main():
    fields, jp = read("jp_v33_v1.csv")
    _, jpf = read("jp_plus_v1.csv")
    fixed = {r["config_id"].replace("JP74f__", "JP74__"): r for r in jpf}
    out = []
    for r in jp:
        if r["config_id"].startswith("JP74__"):
            f = dict(fixed.pop(r["config_id"]))
            f["set"], f["order"] = r["set"], r["order"]
            out.append(f)
        else:
            out.append(r)
    assert not fixed, f"JP74f rows without a JP74 slot: {list(fixed)}"
    write("jp_v33_v2.csv", fields, out)

    fields, st = read("straight_v33_v3.csv")
    _, plus = read("straight_plus_v1.csv")
    base = max(int(r["order"]) for r in st) + 1
    out = list(st)
    for i, r in enumerate(sorted(plus, key=lambda r: int(r["order"]))):
        r = dict(r)
        r["set"], r["order"] = st[0]["set"], str(base + i)
        out.append(r)
    write("straight_v33_v4.csv", fields, out)


if __name__ == "__main__":
    main()
