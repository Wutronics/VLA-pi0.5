#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PYTHON_BIN="${PYTHON_BIN:-/home/ubuntu/miniconda3/envs/lerobot/bin/python}"
exec "$PYTHON_BIN" "$ROOT_DIR/scripts/evaluate/d3_dataset_web_viewer.py" "$@"
