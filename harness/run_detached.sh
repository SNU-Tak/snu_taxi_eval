#!/usr/bin/env bash
# Start run_batch.py detached from the agent session (setsid + nohup), ROS sourced.
#   harness/run_detached.sh LOGFILE run_batch args...
# The batch runs from /tmp (no stray modules from the caller's directory), so LOGFILE and every
# relative path argument (anything with a "/" or naming an existing file) are made absolute here.
# key=value launch overrides (--set-arg plant2_root=/x) are passed unchanged.
abspath() { if [[ "$1" =~ ^[A-Za-z_][A-Za-z0-9_]*= ]]; then echo "$1"; return; fi
            case "$1" in -*|/*) echo "$1" ;; *) if [[ "$1" == */* || -e "$1" ]]; then realpath -m -- "$1"; else echo "$1"; fi ;; esac; }
LOG=$(realpath -m -- "$1"); shift
mkdir -p "$(dirname "$LOG")"
ARGS=()
for a in "$@"; do ARGS+=("$(abspath "$a")"); done
HERE=$(cd "$(dirname "$0")" && pwd)
source /opt/ros/humble/setup.bash
source "$HERE/../../../install/setup.bash"     # workspace install (repo is src/snu_taxi_eval)
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=${SNU_TAXI_EVAL_DOMAIN:-77}   # override when another stack uses 77
cd /tmp
setsid nohup python3 -u "$HERE/run_batch.py" "${ARGS[@]}" >"$LOG" 2>&1 < /dev/null &
echo $!
