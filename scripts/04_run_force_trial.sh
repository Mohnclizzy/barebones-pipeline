#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS="$ROOT/ros2_ws"
LUNA_IP="${1:-${LUNA_HOST:-127.0.0.1}}"

cd "$WS"
source setup_workspace.sh "$LUNA_IP"
python3 src/odisi_driver/odisi_driver/linear_force.py
