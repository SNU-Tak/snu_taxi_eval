#!/usr/bin/env python3
"""Identification record and result report of one harness/run_eval.sh folder.

  eval_report.py versions OUT_DIR      -> OUT_DIR/share/versions.md (first call; later calls versions_<time>.md)
  eval_report.py report OUT_DIR [--final]
                                       -> OUT_DIR/share/result.md, episodes_reviewed.csv, episode_metrics.csv, tally.txt

OUT_DIR/internal/condition.json (written by run_eval.sh) holds the condition of the folder: arms, sets, filters,
rear filter, server folder. The episodes are in OUT_DIR/internal/runs/<set>/ (harness/run_all.sh layout).
Uses only the standard library and the harness scripts next to this file.
"""
import csv
import datetime
import glob
import hashlib
import json
import os
import re
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
WS = os.path.normpath(os.path.join(REPO, "..", ".."))
REF = os.path.join(REPO, "reference", "final_20261207.csv")
SET_ORDER = ("junction", "pedestrian", "junction_pedestrian", "bus_stop", "straight")
NAMES = {"straight": "직선·경사", "junction": "교차로", "pedestrian": "보행자",
         "junction_pedestrian": "교차로 횡단보도", "bus_stop": "버스 정류장"}


def sh(cmd, cwd=None):
    try:
        return subprocess.run(cmd, cwd=cwd, capture_output=True, text=True, timeout=120).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return ""


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def set_configs():
    """set -> config list file, read from harness/run_all.sh so the two never drift."""
    text = open(os.path.join(HERE, "run_all.sh")).read()
    return {m.group(1): m.group(2) for m in re.finditer(r'\[(\w+)\]="(\S+) \S+"', text)}


def planned(cond):
    """set -> [(config_id, scenario_id)] this folder's condition runs (sets, --only filters)."""
    only = [re.compile(x) for x in cond.get("only", [])]
    out = {}
    for s, cfg in set_configs().items():
        if s not in cond["sets"]:
            continue
        rows = csv.DictReader(open(os.path.join(REPO, "configs", cfg + ".csv")))
        out[s] = [(r["config_id"], r["scenario_id"]) for r in rows
                  if not only or any(o.search(r["config_id"]) for o in only)]
    return out


# ── versions ──────────────────────────────────────────────────────────────────

def versions(out_dir):
    cond = json.load(open(os.path.join(out_dir, "internal", "condition.json")))
    lines = [f"# 시료 식별 기록 ({datetime.datetime.now():%Y-%m-%d %H:%M})", "",
             "## 저장소 (`<ws>/src/`)", "", "| 저장소 | branch | commit | 원격에 있음 | 커밋 안 된 파일 |", "|---|---|---|---|---|"]
    warn = []
    unc = os.path.join(out_dir, "internal", "uncommitted")
    for d in sorted(glob.glob(os.path.join(WS, "src", "*"))):
        if not os.path.exists(os.path.join(d, ".git")):
            continue
        name = os.path.basename(d)
        commit = sh(["git", "-C", d, "rev-parse", "--short=10", "HEAD"])
        branch = sh(["git", "-C", d, "rev-parse", "--abbrev-ref", "HEAD"])
        remote = "예" if sh(["git", "-C", d, "branch", "-r", "--contains", "HEAD"]) else "**아니오**"
        dirty = [l for l in sh(["git", "-C", d, "status", "--porcelain", "--untracked-files=no"]).splitlines() if l]
        lines.append(f"| {name} | {branch} | `{commit}` | {remote} | {len(dirty) or ''} |")
        if dirty or remote != "예":
            warn.append(name)
            os.makedirs(unc, exist_ok=True)
            with open(os.path.join(unc, f"{name}.patch"), "w") as f:
                f.write(sh(["git", "-C", d, "diff", "HEAD"]))
    lines += ["", "## CARLA 서버", ""]
    server = cond.get("server_dir", "")
    ver = os.path.join(server, "VERSION")
    lines.append(f"- 폴더: `{server or '(실행 중인 서버 사용)'}`")
    if os.path.exists(ver):
        lines.append(f"- `VERSION`: `{open(ver).read().strip()}`")
    for umap in sorted(glob.glob(os.path.join(server, "CarlaUE4", "Content", "**", "snu_eng_upper.umap"), recursive=True)):
        lines.append(f"- 맵 `{os.path.relpath(umap, server)}` sha256 `{sha256(umap)}`")
    lines += ["", "## 정책 체크포인트·설정 목록", ""]
    try:
        import yaml
        arms = yaml.safe_load(open(os.path.join(HERE, "arms.yaml")))["arms"]
    except Exception:                                   # noqa: BLE001 - recorded as missing
        arms = {}
    for a in cond["arms"]:
        ck = (arms.get(a) or {}).get("checkpoint_path")
        if ck:
            p = ck if os.path.isabs(ck) else os.path.join(WS, ck)
            lines.append(f"- arm `{a}`: `{ck}` sha256 `{sha256(p) if os.path.exists(p) else '(없음)'}`")
        else:
            lines.append(f"- arm `{a}`: 체크포인트 없음 (`{(arms.get(a) or {}).get('args', {}).get('planner', '?')}`)")
    for s, cfg in set_configs().items():
        if s in cond["sets"]:
            p = os.path.join(REPO, "configs", cfg + ".csv")
            lines.append(f"- {s}: `configs/{cfg}.csv` sha256 `{sha256(p)}`")
    lines += ["", "## 환경", ""]
    carla_ver = sh([sys.executable, "-c", "import importlib.metadata as m; print(m.version('carla'))"]) or "?"
    lines.append(f"- python `{sys.version.split()[0]}`, carla `{carla_ver}`")
    lines.append(f"- ROS `{os.environ.get('ROS_DISTRO', '?')}`")
    rl_py = cond.get("rl_python") or os.path.expanduser("~/venvs/plant2/bin/python")
    if any(a not in ("A0v2",) for a in cond["arms"]):
        lines.append(f"- PlanT python `{rl_py}`: torch `{sh([rl_py, '-c', 'import torch; print(torch.__version__)']) or '?'}`")
    gpu = sh(["nvidia-smi", "--query-gpu=name,driver_version", "--format=csv,noheader"])
    lines.append(f"- GPU `{gpu or '?'}`")
    lines += ["", "## 실행·채점 스크립트", ""]
    for p in sorted(glob.glob(os.path.join(HERE, "*.py")) + glob.glob(os.path.join(HERE, "*.sh"))):
        lines.append(f"- `harness/{os.path.basename(p)}` `{sha256(p)[:16]}`")
    share = os.path.join(out_dir, "share")
    os.makedirs(share, exist_ok=True)
    path = os.path.join(share, "versions.md")
    if os.path.exists(path):
        path = os.path.join(share, f"versions_{datetime.datetime.now():%Y%m%d_%H%M%S}.md")
    open(path, "w").write("\n".join(lines) + "\n")
    print(f"versions -> {path}")
    if warn:
        print(f"WARNING: uncommitted or unpushed repos: {', '.join(warn)} (patches in {unc})")


# ── report ────────────────────────────────────────────────────────────────────

def report(out_dir, final=False):
    internal, share = os.path.join(out_dir, "internal"), os.path.join(out_dir, "share")
    runs = os.path.join(internal, "runs")
    cond = json.load(open(os.path.join(internal, "condition.json")))
    plan = planned(cond)
    state = {}
    if os.path.exists(os.path.join(internal, "state.json")):
        state = json.load(open(os.path.join(internal, "state.json")))
    os.makedirs(share, exist_ok=True)
    have = glob.glob(os.path.join(runs, "*", "episodes.csv"))
    reviewed, tally = [], ""
    if have:
        sh([sys.executable, os.path.join(HERE, "review_episodes.py"), runs])
        sh([sys.executable, os.path.join(HERE, "episode_metrics.py"), os.path.join(runs, "episode_metrics.csv"), runs,
            "--samples", os.path.join(runs, "episode_samples.csv.gz")])
        rev = os.path.join(runs, "episodes_reviewed.csv")
        if os.path.exists(rev):
            reviewed = list(csv.DictReader(open(rev)))
            tally = sh([sys.executable, os.path.join(HERE, "final_tally.py"), "--labels", rev,
                        "--metrics", os.path.join(runs, "episode_metrics.csv"),
                        "--samples", os.path.join(runs, "episode_samples.csv.gz"), "--causes", "",
                        "--fig", os.path.join(share, "success_per_set.png")])
            for f in ("episodes_reviewed.csv", "episode_metrics.csv"):
                if os.path.exists(os.path.join(runs, f)):
                    open(os.path.join(share, f), "w").write(open(os.path.join(runs, f)).read())
            open(os.path.join(share, "tally.txt"), "w").write(tally + "\n")
    done = {}
    for r in reviewed:
        done.setdefault(r["set"], set()).add((r["config_id"], r["arm"]))
    ref = {(r["config_id"], r["arm"]): r for r in csv.DictReader(open(REF))} if os.path.exists(REF) else {}

    L = ["# CARLA 평가 결과", ""]
    status = "완료" if final else ("진행 중: " + state.get("current", "") if state.get("current") else "진행 중")
    L += [f"상태: **{status}** · 갱신 {datetime.datetime.now():%Y-%m-%d %H:%M}", "", "## A. 결과", "",
          "| 세트 | 계획 (config × arm) | 끝난 episode | 상태 |", "|---|---|---|---|"]
    for s in SET_ORDER:
        if s not in plan or not plan[s]:
            continue
        n = len(plan[s]) * len(cond["arms"])
        k = len(done.get(s, ()))
        st = state.get("sets", {}).get(s, "진행 전")
        L.append(f"| {NAMES[s]} (`{s}`) | {n} | {k} | {st} |")
    L += ["", "### 성공률·승차감 (`harness/final_tally.py`, 판정기 라벨 + 이 폴더의 manual_labels.csv)", ""]
    L += ["```", tally or "(아직 끝난 episode 없음)", "```", ""]
    if cond.get("rear_filter"):
        L.append("- 후방 TTC 필터 켬(`PLANTSIM_REAR_GUARD=1`): 기준 결과의 `PF`는 필터 없이 돌린 것이라 아래 대조는 참고용입니다.")
    diffs, fails = [], []
    for r in reviewed:
        o = ref.get((r["config_id"], r["arm"]))
        if o and o["judge_label"] != r["judge_label"]:
            diffs.append((r["set"], r["config_id"], r["arm"], o["judge_label"], r["judge_label"]))
        if r["label"] not in ("SUCCESS", "EXCLUDED") and r["scenario_id"] != "LOOP":
            excl = any(x["label"] == "EXCLUDED" for k, x in ref.items() if k[0] == r["config_id"])
            fails.append((r["set"], r["config_id"], r["arm"], r["label"] + (" (공식 집계 제외)" if excl else ""),
                          r.get("contact_flag", "")))
    L += ["### 기준 결과(12-07)와 판정기 라벨 비교", ""]
    compared = sum(1 for r in reviewed if (r["config_id"], r["arm"]) in ref)
    L.append(f"비교한 episode {compared}개, 다른 것 {len(diffs)}개 (`reference/final_20261207.csv`의 `judge_label`).")
    if diffs:
        L += ["", "| 세트 | config | arm | 기준 | 이번 |", "|---|---|---|---|---|"]
        L += [f"| {s} | `{c}` | {a} | {x} | {y} |" for s, c, a, x, y in sorted(diffs)]
    L += ["", "### SUCCESS가 아닌 episode", ""]
    if fails:
        L += ["| 세트 | config | arm | 라벨 | 박스 접촉 표시 |", "|---|---|---|---|---|"]
        L += [f"| {s} | `{c}` | {a} | {lab} | {flag} |" for s, c, a, lab, flag in sorted(fails)]
    else:
        L.append("없음")
    L += ["", "- 박스 접촉 표시는 충돌 센서가 놓쳤을 수 있는 접촉입니다. 영상(`internal/runs/<set>/<episode>/`)을 보고 라벨을 정하면",
          "  `internal/runs/manual_labels.csv`(`config_id,arm,label,note`)에 적고 `harness/eval_report.py report <폴더>`로 다시 집계합니다.",
          "  보고서에 쓴 검토 라벨: `reference/final_20261207_manual_labels.csv`.", "",
          "## B. 조건", "",
          f"- arm: {', '.join(cond['arms'])}" + (" · 후방 TTC 필터 켬" if cond.get("rear_filter") else ""),
          f"- 세트: {', '.join(cond['sets'])}",
          f"- 필터(`--only`, config_id 정규식): {', '.join('`' + x + '`' for x in cond.get('only', [])) or '없음 (전체)'}",
          f"- 영상: {'켬' if cond.get('video') else '끔'} · 서버 폴더: `{cond.get('server_dir') or '(실행 중인 서버)'}` · 시작 {cond.get('started', '')}",
          "- 시료 식별: `versions.md` (저장소 commit, 맵·체크포인트·설정 해시, 환경, 스크립트 해시)", "",
          "## C. 폴더", "",
          "```",
          "share/      result.md(이 파일), versions.md, tally.txt, episodes_reviewed.csv(episode별 라벨), episode_metrics.csv,",
          "            SHA256SUMS(끝난 뒤)",
          "internal/   condition.json, eval.log, runs/<set>/(episodes.csv, episode 폴더: events.json·trace.csv·launch.log·영상),",
          "            uncommitted/(시작 때 커밋 안 된 변경, 있을 때만)",
          "```"]
    open(os.path.join(share, "result.md"), "w").write("\n".join(L) + "\n")
    if final:
        sums = [f"{sha256(os.path.join(share, f))}  {f}" for f in sorted(os.listdir(share))
                if f != "SHA256SUMS" and os.path.isfile(os.path.join(share, f))]
        open(os.path.join(share, "SHA256SUMS"), "w").write("\n".join(sums) + "\n")
    print(f"report -> {os.path.join(share, 'result.md')}")


if __name__ == "__main__":
    if len(sys.argv) < 3 or sys.argv[1] not in ("versions", "report"):
        sys.exit(__doc__)
    if sys.argv[1] == "versions":
        versions(os.path.abspath(sys.argv[2]))
    else:
        report(os.path.abspath(sys.argv[2]), final="--final" in sys.argv[3:])
