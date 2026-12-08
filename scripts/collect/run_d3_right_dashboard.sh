#!/usr/bin/env bash
set -euo pipefail

# The dashboard is read-only and binds only to localhost.  The collector keeps
# running normally if the dashboard is closed in the browser.
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PYTHON_BIN="${PYTHON_BIN:-/home/ubuntu/miniconda3/envs/lerobot/bin/python}"
CONFIG_PATH="${1:-teleoperator/config/config_d3_right_live_test.yaml}"

cd "$ROOT_DIR"
# Refuse a second collector before it can move the arm or compete for cameras.
"$PYTHON_BIN" - <<'PY'
import socket
import sys

for port in (8765, 8766):
    with socket.socket() as sock:
        # Match the dashboard server's bind behavior.  Without SO_REUSEADDR,
        # recently closed localhost connections in TIME_WAIT look like a live
        # collector and block an immediate restart.
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            sock.bind(("127.0.0.1", port))
        except OSError as exc:
            print(f"[启动拒绝] 本机端口 {port} 已占用：{exc}。请先退出旧采集进程。", file=sys.stderr)
            sys.exit(1)
PY

setsid "$PYTHON_BIN" -m teleoperator.dashboard.server --host 127.0.0.1 --port 8765 &
DASHBOARD_PID=$!
COLLECTOR_PID=""
cleanup() {
  trap - EXIT INT TERM
  if [[ -n "$COLLECTOR_PID" ]]; then
    # Let Python save/finalize an active episode before removing forked image
    # writers, which otherwise retain all V4L and telemetry file descriptors.
    if kill -0 "$COLLECTOR_PID" 2>/dev/null; then
      kill -TERM "$COLLECTOR_PID" 2>/dev/null || true
      for _ in {1..600}; do
        kill -0 "$COLLECTOR_PID" 2>/dev/null || break
        sleep 0.2
      done
    fi
    if kill -0 "$COLLECTOR_PID" 2>/dev/null; then
      echo "[退出警告] 采集主进程仍在保存数据；未强制终止，请等待其完成。" >&2
    else
      kill -TERM -- "-$COLLECTOR_PID" 2>/dev/null || true
    fi
  fi
  kill -TERM -- "-$DASHBOARD_PID" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

echo "Dashboard: http://127.0.0.1:8765"
setsid "$PYTHON_BIN" teleoperator/main.py --config "$CONFIG_PATH" &
COLLECTOR_PID=$!
wait "$COLLECTOR_PID"
