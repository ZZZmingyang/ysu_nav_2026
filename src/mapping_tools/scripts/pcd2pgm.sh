#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/_common.sh"

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
    echo "用法：$0 [输入 PCD，默认 data/new_run_clean/map.pcd] [额外 ROS 参数，例如 -p map_resolution:=0.1]"
    exit 0
fi

pcd="${1:-$TOOLKIT_ROOT/data/new_run_clean/map.pcd}"
if (( $# )); then shift; fi
if [[ ! -f "$pcd" ]]; then
    echo "PCD 文件不存在：$pcd" >&2
    exit 1
fi
toolkit_source_workspace
exec ros2 run pcd2pgm pcd2pgm_node --ros-args \
    --params-file "$TOOLKIT_ROOT/src/pcd2pgm/config/pcd2pgm.yaml" \
    -p "pcd_file:=$pcd" -p thre_radius:=0.5 "$@"
