#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS="$ROOT/ros2_ws"
LUNA_IP="${1:-${LUNA_HOST:-127.0.0.1}}"

cd "$WS"
source setup_workspace.sh "$LUNA_IP"
ros2 run odisi_driver live_shape_plot \
  --model power \
  --plot-length-m 0.30 \
  --segment-from tip \
  --rate-hz 5 \
  --recid "$(date +%b%d_%H%M%S)"
