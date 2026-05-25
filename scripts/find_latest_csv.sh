#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
find "$ROOT/ros2_ws/data/trials" -name "vertical_force_data_*.csv" -printf "%T@ %p\n" | sort -n | tail -1
