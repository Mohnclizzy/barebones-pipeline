#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS="$ROOT/ros2_ws"
LUNA_IP="${1:-${LUNA_HOST:-}}"

if [ -z "$LUNA_IP" ]; then
  echo "Usage: scripts/01_start_driver.sh THE_LUNA_IP"
  exit 1
fi

cd "$WS"
source setup_workspace.sh "$LUNA_IP"
ros2 launch odisi_driver odisi_driver.launch.py
