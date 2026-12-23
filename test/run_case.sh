#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../../.."
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export ROS_DOMAIN_ID=$((88 + $$ % 12)) ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export GZ_PARTITION=tianbot_mini_sim_acceptance_$$_$1 LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=4
unset ROS_STATIC_PEERS
if [[ "$1" == follow ]]; then source "$HOME/projects/abc_swarm_jazzy_ws/install/local_setup.bash"; fi
mkdir -p evidence
case "$1" in
  mini1|mini2) robots=("$1"); params=("model:=$1" "name:=$1");;
  dual) robots=(mini1 mini2); params=(model2:=mini2);;
  follow) robots=(mini1 mini2 --follow); params=(model2:=mini2 follow:=true);;
  *) exit 2;;
esac
env --default-signal=INT ros2 launch tianbot_mini_sim simulation.launch.py "${params[@]}" >"evidence/$1.log" 2>&1 &
sim=$!
trap 'children=$(pgrep -P "$sim" -f "^gz sim .* /tmp/tianbot-mini-sim-" || :); kill -INT "$sim" 2>/dev/null || :; wait "$sim" || :; if [[ -n "$children" ]]; then kill -KILL $children 2>/dev/null || :; fi' EXIT
timeout 95 python3 -u src/tianbot_mini_sim/test/probe.py "${robots[@]}" | tee "evidence/$1-probe.jsonl"
