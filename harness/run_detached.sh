#!/usr/bin/env bash
# Start run_batch.py detached from the agent session (setsid + nohup), ROS sourced.
#   harness/run_detached.sh LOGFILE run_batch args...
LOG=$1; shift
HERE=$(cd "$(dirname "$0")" && pwd)
source /opt/ros/humble/setup.bash
source "$HERE/../../../install/setup.bash"     # workspace install (repo is src/snu_taxi_eval)
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=77
cd /tmp
setsid nohup python3 -u "$HERE/run_batch.py" "$@" >"$LOG" 2>&1 < /dev/null &
echo $!
