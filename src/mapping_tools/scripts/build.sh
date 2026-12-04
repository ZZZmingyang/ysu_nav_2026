#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/_common.sh"

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
    echo "用法：$0 [额外 CMake 参数，例如 -DBUILD_TESTING=ON]"
    exit 0
fi

toolkit_source_ros
cd "$TOOLKIT_WORKSPACE_ROOT"
exec colcon build --symlink-install --packages-select cleanup pcd2pgm \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF "$@"
