#!/usr/bin/env bash
# Shared paths and environment setup for the command scripts.

TOOLKIT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
TOOLKIT_WORKSPACE_ROOT="$(cd -- "$TOOLKIT_ROOT/../.." && pwd)"

toolkit_source_ros() {
    if [[ ! -f /opt/ros/humble/setup.bash ]]; then
        echo "未找到 ROS 2 Humble：/opt/ros/humble/setup.bash" >&2
        exit 1
    fi
    source /opt/ros/humble/setup.bash
}

toolkit_source_workspace() {
    toolkit_source_ros
    if [[ ! -f "$TOOLKIT_WORKSPACE_ROOT/install/setup.bash" ]]; then
        echo "请先运行 $TOOLKIT_ROOT/scripts/build.sh 编译项目。" >&2
        exit 1
    fi
    source "$TOOLKIT_WORKSPACE_ROOT/install/setup.bash"
}
