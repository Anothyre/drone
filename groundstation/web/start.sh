#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"

if [[ ! -f "dist/index.html" ]]; then
  echo "[gs] building UI ..."
  npm install
  npm run build
fi

if [[ "${1:-}" == "mock" ]]; then
  shift
  python3 ../mock_drone.py &
  MOCK_PID=$!
  trap 'kill "$MOCK_PID" 2>/dev/null || true' EXIT
  python3 public/bridge/bridge.py --open --local "$@"
else
  python3 public/bridge/bridge.py --open --log "$@"
fi
