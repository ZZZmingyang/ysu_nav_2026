#!/usr/bin/env bash
# Run in a sourced Humble shell. Keep logs and evidence if a trial fails.
set -eu
output=$(mktemp -d "${1:-/tmp}/mid360-cart.XXXXXX")
echo "Trial evidence: $output"
export ROS_LOCALHOST_ONLY=1
base_domain=${ROS_DOMAIN_ID:-190}
mode_index=0
for mode in single dual; do
  (
    export ROS_DOMAIN_ID=$((base_domain + mode_index))
    export IGN_PARTITION="mid360_cart_${BASHPID}_${mode}"
    env --default-signal=INT ros2 launch mid360_cart_bench cart.launch.py mode:="$mode" \
      >"$output/$mode.launch.log" 2>&1 &
    launch_pid=$!
    trap 'kill -INT "$launch_pid" 2>/dev/null || true; wait "$launch_pid" || true' EXIT
    ros2 run mid360_cart_bench measure.py "$mode" "$output/$mode.json"
  )
  mode_index=1
done
