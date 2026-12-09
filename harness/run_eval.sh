#!/usr/bin/env bash
# One command for the CARLA evaluation: every set in order, a result report after each set, then the final tables.
#
#   harness/run_eval.sh OUT_DIR [options]
#     --arms A0v2,PF        arms of harness/arms.yaml, comma-separated (default A0v2,PF: sampling + final PlanT)
#     --sets "junction pedestrian ..."
#                           sets in this order (default: junction pedestrian junction_pedestrian bus_stop straight)
#     --scenario ID         only this scenario, e.g. J17_J1, P06g, Bicee (repeatable; = --only '^ID__')
#     --only REGEX          only configs whose config_id matches (repeatable, Python re.search)
#     --rear-filter         PlanT with the rear TTC filter (PLANTSIM_REAR_GUARD=1; not in the report's PF numbers)
#     --video               episode videos (chase / top views, about 40 GB for a full arm)
#     --server-dir DIR      CARLA package folder with CarlaUE4.sh (default $SNU_TAXI_CARLA_DIR)
#     --rl-python PY        python with torch for the PlanT node (default: launch default ~/venvs/plant2/bin/python)
#   Examples
#     harness/run_eval.sh results/eval_full                                    # everything, both arms (~4-5 h per arm)
#     harness/run_eval.sh results/eval_j17 --scenario J17_J1 --scenario J17_J2 # two junction scenarios, both arms
#     harness/run_eval.sh results/eval_ped --sets pedestrian --arms PF --video
#
# OUT_DIR/share/result.md is rewritten after every set: per-set progress, success and ride tables
# (harness/final_tally.py), the judge labels compared with the report's run (reference/final_20261207.csv), and
# every episode that did not end SUCCESS. OUT_DIR/share/versions.md records the commits of every repository in
# <ws>/src, the map / checkpoint / config hashes, the environment and the script hashes (a warning, and patches
# in internal/uncommitted/, when a repository has uncommitted or unpushed changes).
# Running the same OUT_DIR again resumes (finished episodes are skipped) or adds sets / scenarios; the arms and
# the rear filter are fixed per folder. Ctrl+C ends the current episode cleanly and writes the report.
# The CARLA server the harness starts (port 3000) is shut down at the end (SIGTERM, SIGKILL after 30 s); a server
# that was already listening on port 3000 before the start is left running.
# Needs: the built workspace (<ws>/install), ROS 2 Humble, the carla wheel; see README "준비".
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
REPO=$(dirname "$HERE")
if [ $# -lt 1 ] || [[ "$1" == -* ]]; then sed -n '2,29p' "$0"; exit 2; fi
OUT=$(realpath -m -- "$1"); shift
ARMS=A0v2,PF
SETS="junction pedestrian junction_pedestrian bus_stop straight"
ONLY=(); REAR=0; VIDEO=0; SERVER=${SNU_TAXI_CARLA_DIR:-}; RLPY=""
while [ $# -gt 0 ]; do
  case "$1" in
    --arms) ARMS=$2; shift ;;
    --sets) SETS=$2; shift ;;
    --scenario) ONLY+=("^$2__"); shift ;;
    --only) ONLY+=("$2"); shift ;;
    --rear-filter) REAR=1 ;;
    --video) VIDEO=1 ;;
    --server-dir) SERVER=$(realpath -m -- "$2"); shift ;;
    --rl-python) RLPY=$2; shift ;;
    *) echo "unknown option $1 (see harness/run_eval.sh without arguments)"; exit 2 ;;
  esac
  shift
done
for s in $SETS; do
  grep -q "\[$s\]=" "$HERE/run_all.sh" || { echo "unknown set $s"; exit 2; }
done
if [ -n "$SERVER" ] && [ ! -x "$SERVER/CarlaUE4.sh" ]; then
  echo "no CarlaUE4.sh in $SERVER (--server-dir / SNU_TAXI_CARLA_DIR: the extracted snu_upper_eng_v3.3 folder)"; exit 2
fi
[ -f "$REPO/../../install/setup.bash" ] || { echo "workspace not built: $REPO/../../install/setup.bash missing"; exit 2; }
mkdir -p "$OUT/share" "$OUT/internal/runs"
LOG=$OUT/internal/eval.log
log() { echo "$(date '+%F %T') $*" | tee -a "$LOG"; }

# condition of the folder: arms and rear filter fixed, sets / filters accumulate
python3 - "$OUT/internal/condition.json" "$ARMS" "$REAR" "$SETS" "$VIDEO" "$SERVER" "$RLPY" "${ONLY[@]+"${ONLY[@]}"}" <<'EOF' || exit 2
import datetime, json, os, sys
path, arms, rear, sets, video, server, rlpy, only = sys.argv[1], sys.argv[2].split(","), sys.argv[3] == "1", \
    sys.argv[4].split(), sys.argv[5] == "1", sys.argv[6], sys.argv[7], sys.argv[8:]
new = dict(arms=arms, rear_filter=rear, sets=sets, only=only, video=video, server_dir=server, rl_python=rlpy,
           started=f"{datetime.datetime.now():%Y-%m-%d %H:%M}")
if os.path.exists(path):
    old = json.load(open(path))
    if old["arms"] != arms or old["rear_filter"] != rear:
        sys.exit(f"{path}: this folder runs arms {old['arms']} rear filter {old['rear_filter']}; use a new OUT_DIR")
    # a later call may add sets or filters; an empty filter means the whole set
    old["sets"] = old["sets"] + [s for s in sets if s not in old["sets"]]
    old["only"] = [] if not only or not old["only"] else old["only"] + [o for o in only if o not in old["only"]]
    old.update(video=old["video"] or video, server_dir=server or old["server_dir"], rl_python=rlpy or old["rl_python"])
    new = old
json.dump(new, open(path, "w"), indent=1)
EOF

state() {  # state <set> <text> [current]; "진행 전" / "해당 없음" only fill a set this folder has not run yet
  python3 - "$OUT/internal/state.json" "$1" "$2" "${3:-}" <<'EOF'
import json, os, sys
path, s, text, cur = sys.argv[1:5]
st = json.load(open(path)) if os.path.exists(path) else {"sets": {}}
if text not in ("진행 전", "해당 없음") or st["sets"].get(s) in (None, "진행 전", "해당 없음"):
    st["sets"][s] = text
st["current"] = cur
json.dump(st, open(path, "w"), indent=1)
EOF
}

port_open() { (exec 3<>/dev/tcp/127.0.0.1/3000) 2>/dev/null; }
close_carla() {  # the harness's server only: CarlaUE4 on port 3000, started after this script
  [ "$PREEXIST" = 1 ] && return
  local pids
  pids=$(pgrep -f -- '[C]arlaUE4-Linux-Shipping.*-carla-rpc-port=3000' || true)
  [ -z "$pids" ] && return
  kill -TERM $pids 2>/dev/null
  for _ in $(seq 30); do sleep 1; kill -0 $pids 2>/dev/null || break; done
  kill -0 $pids 2>/dev/null && kill -KILL $pids 2>/dev/null
  log "carla closed (pid $pids)"
}
PREEXIST=0; port_open && PREEXIST=1
log "start: arms $ARMS, sets [$SETS], filters [${ONLY[*]+${ONLY[*]}}], rear filter $REAR, video $VIDEO, server ${SERVER:-(running)}"
python3 "$HERE/eval_report.py" versions "$OUT" | tee -a "$LOG"
for s in $SETS; do state "$s" "진행 전"; done
python3 "$HERE/eval_report.py" report "$OUT" >/dev/null

ARGS=()
for o in "${ONLY[@]+"${ONLY[@]}"}"; do ARGS+=(--only "$o"); done
[ "$VIDEO" = 1 ] && ARGS+=(--record-video)
[ -n "$SERVER" ] && ARGS+=(--server-dir "$SERVER")
[ -n "$RLPY" ] && ARGS+=(--set-arg "rl_python=$RLPY")
STOPPED=0
trap 'STOPPED=1' INT TERM
count() {  # configs of set $1 that this call's filters select
  python3 - "$HERE" "$1" "${ONLY[@]+"${ONLY[@]}"}" <<'EOF'
import csv, os, re, sys
here, s, only = sys.argv[1], sys.argv[2], [re.compile(x) for x in sys.argv[3:]]
sys.path.insert(0, here)
import eval_report as E
rows = csv.DictReader(open(os.path.join(E.REPO, "configs", E.set_configs()[s] + ".csv")))
print(sum(1 for r in rows if not only or any(o.search(r["config_id"]) for o in only)))
EOF
}
for s in $SETS; do
  [ -f "$OUT/internal/stop" ] && { log "stop file: not starting $s"; break; }
  if [ "$(count "$s")" = 0 ]; then
    log "set $s: no config matches the filters, skipped"
    state "$s" "해당 없음" ""
    continue
  fi
  state "$s" "진행 중" "$s"
  python3 "$HERE/eval_report.py" report "$OUT" >/dev/null
  log "set $s: start"
  PLANTSIM_REAR_GUARD=$REAR SETS=$s "$HERE/run_all.sh" "$OUT/internal/runs" "$ARMS" "${ARGS[@]+"${ARGS[@]}"}" >>"$LOG" 2>&1
  rc=$?
  log "set $s: end (run_all exit $rc) $(tail -n 1 "$OUT/internal/runs/$s/launcher.log" 2>/dev/null)"
  if [ "$STOPPED" = 1 ] || [ "$rc" = 130 ]; then
    state "$s" "중단됨" ""
    break
  fi
  state "$s" "완료" ""
  python3 "$HERE/eval_report.py" report "$OUT" | tee -a "$LOG"
done
if [ "$STOPPED" = 1 ] || [ -f "$OUT/internal/stop" ]; then
  close_carla
  python3 "$HERE/eval_report.py" report "$OUT" | tee -a "$LOG"
  log "stopped; run the same command again to resume"
  exit 130
fi
close_carla
python3 "$HERE/eval_report.py" report "$OUT" --final | tee -a "$LOG"
log "done: $OUT/share/result.md"
