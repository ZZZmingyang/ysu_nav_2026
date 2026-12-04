#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/_common.sh"

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
    echo "用法：$0 [输出地图前缀，默认 data/maps/map] [map_saver_cli 参数...]"
    echo "需保持 pcd2pgm.sh 运行，输出为 <前缀>.pgm 和 <前缀>.yaml。"
    exit 0
fi

output="${1:-$TOOLKIT_ROOT/data/maps/map}"
if (( $# )); then shift; fi
if [[ -e "$output.pgm" || -e "$output.yaml" ]]; then
    echo "地图已存在，请指定其他输出前缀：$output" >&2
    exit 1
fi
toolkit_source_workspace
mkdir -p -- "$(dirname -- "$output")"
exec ros2 run nav2_map_server map_saver_cli -t /map -f "$output" --fmt pgm "$@"
