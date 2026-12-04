#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/_common.sh"

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
    echo "用法：$0 [逐帧 PCD 目录，默认 data/new_run] [输出目录，默认输入目录_clean] [清理参数...]"
    exit 0
fi

input="${1:-$TOOLKIT_ROOT/data/new_run}"
output="${2:-${input%/}_clean}"
if (( $# )); then shift; fi
if (( $# )); then shift; fi
toolkit_source_workspace
exec ros2 run cleanup clean_map_bundle --in "$input" --out "$output" \
    --pcd-frame world "$@"
