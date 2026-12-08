#!/usr/bin/env python3
"""Overnight TIMEOUT episodes under the general-mode judging (STALL / TIMEOUT_CAP, README "판정"), from the traces only (no re-run).

  rejudge_timeouts.py AUDIT_CSV OUT_MD
AUDIT_CSV = precheck/q2_timeout/timeout_audit.csv (timeout_audit.py). For each episode the trace is
read again: STALL fires when the ego stays below 0.1 m/s for 20 s with the road ahead clear. The
overnight traces have no per-tick speeds of the other actors, so "clear" is taken from the scenario:
J1 before the crossing car is released (no release event) and a J2 lead whose gap is growing count as
clear; a stop shorter than 20 s inside the trace cannot be a STALL yet. The traces end at T_max, so an
episode still moving then has no new label from the trace: it is marked "open (moving at T_max)" with
the extra time it would have needed at its last-10-s speed. TIMEOUT_CAP (max(300 s, 3 T_max)) cannot
be reached inside a trace.
"""
import csv
import json
import os
import sys

RES = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "results"))
STALL_S, STALL_V = 20.0, 0.1


def main():
    audit, out = sys.argv[1], sys.argv[2]
    rows = list(csv.DictReader(open(audit)))
    lines = ["| set | config | arm | old label | new label | judge line reached | stop reason / state | detail |",
             "|---|---|---|---|---|---|---|---|"]
    counts = {}
    for r in rows:
        ep = f"{r['config']}__{r['arm']}__r0"
        d = os.path.join(RES, r["run"], ep)
        tr = list(csv.DictReader(open(os.path.join(d, "trace.csv"))))
        ev = json.load(open(os.path.join(d, "events.json")))
        t0 = next(e["sim_t"] for e in ev if e["event"] == "t0")
        released = any(e["event"] == "release" for e in ev)
        stall_at, since = None, None
        for q in tr:
            t = float(q["sim_t"]) - t0
            if t < 0:
                continue
            if float(q["v"]) < STALL_V:
                since = t if since is None else since
                if t - since >= STALL_S and stall_at is None:
                    stall_at = t
            else:
                since = None
        if "_J1" in r["config"]:
            why = ("출발 직후 정지(정책), 교차차 미출발" if not released else "교차 구간 정지")
        elif r["end_state"].startswith("stopped"):
            why = "앞차 뒤 정지 후 재출발 실패(앞차 간격 증가 중)"
        else:
            why = "느린 앞차 추종, 주행 중"
        if stall_at is not None:
            new = "STALL"
            detail = f"{stall_at:.1f} s에 STALL (정지 {stall_at - STALL_S:.1f} s부터)"
        elif r["end_state"].startswith("stopped"):
            new = "open (정지 중, trace 끝)"
            detail = (f"T_max까지 정지 {r['T_max_s']} − {r['end_state'].split('=')[1].split()[0]} s; "
                      "정지가 이어지면 20 s 뒤 STALL")
        else:
            new = "open (주행 중, trace 끝)"
            detail = f"마지막 10 s {r['v_last10_mps']} m/s, 판정선까지 {r['left_to_line_m']} m → 약 {r['t_more_needed_s']} s 더 (늦음)"
        counts[new] = counts.get(new, 0) + 1
        lines.append(f"| {r['run']} | {r['config']} | {r['arm']} | TIMEOUT | {new} | 아니오 "
                     f"({r['progress_pct']} %) | {why} | {detail} |")
    text = ("# 밤샘 TIMEOUT 24건: general 모드 판정(STALL·TIMEOUT_CAP)을 trace에만 적용한 대조표\n\n"
            "재실행 없음. trace가 T_max에서 끝나므로, 그때까지 STALL 조건이 채워진 경우만 새 라벨이 정해진다. "
            "앞이 비었는지는 시나리오로 정했다(J1: 교차차 release 전이면 빈 것, J2: 앞차 간격이 커지면 빈 것). "
            "TIMEOUT_CAP(max(300 s, 3 T_max))은 trace 안에서 도달할 수 없다. "
            "생성: harness/rejudge_timeouts.py\n\n"
            + "요약: " + ", ".join(f"{k} {v}" for k, v in counts.items()) + "\n\n" + "\n".join(lines) + "\n")
    open(out, "w").write(text)
    print(text)


if __name__ == "__main__":
    main()
