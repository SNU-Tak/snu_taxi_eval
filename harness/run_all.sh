#!/usr/bin/env bash
# Run eval set v2 (5 sets, 211 configs; 12-07 final: JP74 -> JP74f, straight v7 = fixed D2 + J54b + old G0c/G4c/G5c D2, bus v3 = <stop>d without gap 12) for one or more arms, one set after another.
#
#   harness/run_all.sh OUT_DIR ARMS [run_batch args...]
#   harness/run_all.sh results/plant_v9_20261210 P9 --record-video
#   harness/run_all.sh results/p06_check P9 --only '^P06__'          # same filter on every set
#   SETS="pedestrian junction_pedestrian" harness/run_all.sh results/ped_only P9
#
# OUT_DIR/<set>/ gets episodes.csv and one folder per episode; OUT_DIR/run_all.log the start and end
# of each set. Re-running the same command resumes (finished episodes are skipped), so use a new
# OUT_DIR for every planner version. Extra arguments go to run_batch.py on every set (see
# run_batch.py --help), e.g. --record-video, --only REGEX, --set-arg key=value, --server-dir DIR.
# Server: port 3000, off-screen unless --server-windowed is given. ROS domain: SNU_TAXI_EVAL_DOMAIN
# (default 77). After the run: harness/review_episodes.py OUT_DIR.
# Ctrl+C (SIGINT / SIGTERM): the running batch gets SIGINT (it ends the current episode cleanly) and no
# further set starts; the batch itself runs detached, so closing the terminal does not stop it.
set -u
if [ $# -lt 2 ]; then
  sed -n '2,15p' "$0"
  exit 2
fi
HERE=$(cd "$(dirname "$0")" && pwd)
REPO=$(dirname "$HERE")
OUT=$(realpath -m -- "$1"); ARMS=$2; shift 2
DEADLINE=${DEADLINE:-$(date -d '+3 days' +%Y-%m-%dT%H:%M)}
SETS=${SETS:-"junction pedestrian junction_pedestrian bus_stop straight"}
declare -A CFG=([junction]="jct_v33_v7 jct_v33" [pedestrian]="ped_v33_v2 ped_v33"
                [junction_pedestrian]="jp_v33_v2 jp_v33" [bus_stop]="bus_v33_v3 bus_v33"
                [straight]="straight_v33_v7 straight_v33")
cd "$REPO"
mkdir -p "$OUT"
STOPPED=0; pid=""
trap 'STOPPED=1; [ -n "$pid" ] && kill -INT "$pid" 2>/dev/null' INT TERM
for s in $SETS; do
  [ -n "${CFG[$s]:-}" ] || { echo "unknown set $s (one of ${!CFG[*]})"; exit 2; }
  set -- ${CFG[$s]} "$@"; csv=$1; name=$2; shift 2
  mkdir -p "$OUT/$s"
  echo "$(date +%T) start $s" | tee -a "$OUT/run_all.log"
  pid=$(harness/run_detached.sh "$OUT/$s/launcher.log" --configs "configs/$csv.csv" --set "$name" \
        --phase full --out "$OUT/$s" --scenario-dir "scenarios/$s" --arms "$ARMS" --port 3000 \
        --deadline "$DEADLINE" "$@")
  while kill -0 "$pid" 2>/dev/null; do sleep 10 || true; done
  echo "$(date +%T) done $s: $(tail -n 1 "$OUT/$s/launcher.log")" | tee -a "$OUT/run_all.log"
  if [ "$STOPPED" = 1 ]; then echo "$(date +%T) STOPPED" | tee -a "$OUT/run_all.log"; exit 130; fi
done
echo "$(date +%T) ALL_DONE" | tee -a "$OUT/run_all.log"
