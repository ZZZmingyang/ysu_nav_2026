#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/_common.sh"

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
    echo "用法：$0 [RViz 参数...]；使用 pcd2pgm 自带配置预览点云和栅格。"
    exit 0
fi

toolkit_source_workspace
exec ros2 run rviz2 rviz2 -d "$TOOLKIT_ROOT/src/pcd2pgm/rviz/pcd2pgm.rviz" "$@"
