#!/usr/bin/env bash
# bootloader 构建入口，实现统一在 build_bootloader.py。
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
PY="$(command -v python || command -v python3 || true)"
if [ -z "$PY" ]; then
    echo "找不到 python，请安装 Python 3 或直接运行 build_bootloader.py" >&2
    exit 1
fi
exec "$PY" "$ROOT/Bootloader/build_bootloader.py" "$@"
