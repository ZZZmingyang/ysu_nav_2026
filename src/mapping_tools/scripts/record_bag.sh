#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/_common.sh"

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
    echo "用法：$0 [输出 bag 目录]；默认保存到 data/bags/ 下的时间命名目录。"
    exit 0
fi
if (( $# > 1 )); then
    echo "用法：$0 [输出 bag 目录]" >&2
    exit 2
fi

toolkit_source_ros
args=()
if (( $# )); then
    args+=("output:=$1")
fi
exec ros2 launch "$TOOLKIT_ROOT/launch/record_bag.launch.py" "${args[@]}"
