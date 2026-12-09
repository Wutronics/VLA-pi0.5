#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
swanlab_bin="${SWANLAB_BIN:-$project_root/.venv-swanlab/bin/swanlab}"
run_path="${1:?pass the local SwanLab run directory}"
cloud_run_id="${2:?pass the cloud run ID}"
interval_seconds="${3:-60}"
training_unit="${TRAINING_UNIT:-pi05-d3-lora-20261209.service}"

if [[ ! -x "$swanlab_bin" || ! -d "$run_path" ]]; then
  echo "SwanLab executable or local run directory is missing" >&2
  exit 1
fi
if [[ ! "$interval_seconds" =~ ^[1-9][0-9]*$ ]]; then
  echo "interval_seconds must be a positive integer" >&2
  exit 2
fi

sync_once() {
  "$swanlab_bin" sync "$run_path" \
    --workspace Wutronics --project d3-pi05 --id "$cloud_run_id"
}

while systemctl --user is-active --quiet "$training_unit"; do
  if ! sync_once; then
    echo "SwanLab sync failed; will retry in ${interval_seconds}s" >&2
  fi
  sleep "$interval_seconds"
done

# Capture final scalars/finish event after the training service exits.
sync_once
