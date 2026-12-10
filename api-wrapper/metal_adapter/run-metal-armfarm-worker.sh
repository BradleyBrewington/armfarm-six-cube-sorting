#!/usr/bin/env bash
set -eo pipefail
side="$1"
stop_file="$2"
offline=0
if [[ $# == 3 && ( "$2" == "--offline-pair-scene" || "$2" == "--offline-pair-trace" ) ]]; then
  offline=1
  receipt="$(realpath -e -- "$3")"
elif [[ $# != 2 || "$2" == --offline-* ]]; then
  echo "Expected SIDE STOP_FILE or SIDE --offline-pair-scene RECEIPT" >&2
  exit 2
fi
scripts="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "$HOME/metal-python-ros/metal_ros2/install/setup.bash"
set -u
export ROS_LOCALHOST_ONLY=1
profile="$(dirname -- "$scripts")"
case "$side" in
  left) frame="$profile/camera-wood-frame-provisional.json"; export ROS_DOMAIN_ID=78 ;;
  right) frame="$profile/right-camera-wood-frame-provisional.json"; export ROS_DOMAIN_ID=79 ;;
  *) exit 2 ;;
esac
if [[ "$offline" == 1 ]]; then
  if [[ "$side" == left ]]; then export ROS_DOMAIN_ID=86; else export ROS_DOMAIN_ID=87; fi
fi
export EMMA_ENCODER_OFFSETS_DEG="$(cat "$profile/$side-gravity-offsets.txt")"
export PYTHONPATH="$scripts:$scripts/../provisioning/arm_drivers:$profile:$HOME${PYTHONPATH:+:$PYTHONPATH}"
export LD_LIBRARY_PATH="$profile/metal_sdk/lib/x64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
if ros2 service list --no-daemon | grep -Fxq /apply_planning_scene; then
  echo 'ArmFarm planning domain is already occupied' >&2
  exit 1
fi
selected_model="$(python3 "$scripts/metal_kinematic_model.py" --frame "$frame" --moveit-path)"
if test -n "$selected_model"; then
  export METAL_MOVEIT_URDF_PATH="$selected_model"
  setsid ros2 launch "$scripts/metal_move_group.launch.py" >&2 &
else
  setsid ros2 launch metal_with_gripper_moveit move_group.launch.py >&2 &
fi
scene_pid=$!
trap 'kill -TERM -- "-$scene_pid" 2>/dev/null || true; wait "$scene_pid" 2>/dev/null || true' EXIT
ready=0
for _ in {1..40}; do
  if ros2 service list --no-daemon | grep -Fxq /check_state_validity; then ready=1; break; fi
  sleep .25
done
test "$ready" = 1
python3 "$HOME/moveit-apply-wood.py" --frame "$frame" >&2
python3 "$HOME/moveit-apply-camera-stand.py" --frame "$frame" >&2
python3 "$HOME/moveit-apply-wrist-camera.py" --frame "$frame" >&2
if [[ "$offline" == 1 ]]; then
  if [[ "$2" == "--offline-pair-trace" ]]; then
    python3 "$scripts/metal_pair_trace.py" "$side" "$frame" "$receipt"
  else
    python3 "$scripts/metal_pair_scene.py" "$side" "$frame" "$receipt"
  fi
else
  python3 -u "$scripts/metal_armfarm_worker.py" "$side" "$stop_file"
fi
