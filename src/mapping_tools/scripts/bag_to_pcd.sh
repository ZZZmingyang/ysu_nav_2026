#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/_common.sh"

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
    echo "用法：$0 <bag 目录> [输出目录，默认 data/new_run]"
    exit 0
fi
if (( $# < 1 || $# > 2 )); then
    echo "用法：$0 <bag 目录> [输出目录]" >&2
    exit 2
fi

# Import the original converter and supply paths without editing its source.
exec python3 -B - "$TOOLKIT_ROOT/tools/bag_to_pcd" "$1" \
    "${2:-$TOOLKIT_ROOT/data/new_run}" <<'PY'
from importlib.machinery import SourceFileLoader
from importlib.util import module_from_spec, spec_from_loader
from pathlib import Path
import sys

loader = SourceFileLoader("toolkit_bag_to_pcd", sys.argv[1])
module = module_from_spec(spec_from_loader(loader.name, loader))
loader.exec_module(module)
module.BAG_PATH = Path(sys.argv[2]).expanduser().resolve()
module.OUTPUT_PATH = Path(sys.argv[3]).expanduser().resolve()
module.main()
PY
