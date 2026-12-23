#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../../.."
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export ROS_DOMAIN_ID=109 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export GZ_PARTITION="tianbot_mini_sim_room_$$" LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=4
unset ROS_STATIC_PEERS
mkdir -p evidence
mode=$1
robot=${2:-mini1}
label="room-$mode"
map_prefix="$PWD/evidence/room_map"
if [[ "$robot" == mini2 && "$mode" != collision ]]; then
  label="$label-mini2"
  map_prefix="$map_prefix-mini2"
fi
if [[ "$mode" == collision ]]; then
  robot=mini2
  args=(model:=mini2 name:=mini2 x:=0.86 y:=-1.45 yaw:=-1.57079632679)
else
  args=(model:="$robot" name:="$robot")
fi
env --default-signal=INT ros2 launch tianbot_mini_sim simulation.launch.py world:=room_mini "${args[@]}" > "evidence/$label-gz.log" 2>&1 &
sim=$!
stack=
cleanup() {
  children=$(pgrep -P "$sim" -f '^gz sim .* /tmp/tianbot-mini-sim-' || :)
  if [[ -n "$stack" ]]; then kill -INT "$stack" 2>/dev/null || :; wait "$stack" || :; fi
  kill -INT "$sim" 2>/dev/null || :
  wait "$sim" || :
  if [[ -n "$children" ]]; then kill -KILL $children 2>/dev/null || :; fi
}
trap cleanup EXIT
if [[ "$mode" != collision ]]; then
  env --default-signal=INT ros2 launch tianbot_mini_sim room_stack.launch.py mode:="$mode" name:="$robot" map:="$map_prefix.yaml" > "evidence/$label-stack.log" 2>&1 &
  stack=$!
fi
timeout 135 python3 -u src/tianbot_mini_sim/test/room_probe.py "$mode" --name "$robot" --map-prefix "$map_prefix" | tee "evidence/$label-probe.jsonl"
