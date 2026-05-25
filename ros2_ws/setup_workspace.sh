#!/usr/bin/env bash
# Usage:
#   source setup_workspace.sh 10.159.xx.xx
# or:
#   export LUNA_HOST=10.159.xx.xx
#   source setup_workspace.sh

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR" || return 1

source /opt/ros/humble/setup.bash

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export LUNA_HOST="${1:-${LUNA_HOST:-127.0.0.1}}"
export LUNA_PORT="${LUNA_PORT:-50000}"

if [ -f install/setup.bash ]; then
  source install/setup.bash
else
  echo "Workspace is not built yet. Run: colcon build --packages-select odisi_msgs odisi_driver"
fi

mkdir -p data/trials plots

echo "ODiSI workspace ready"
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
echo "LUNA_HOST=$LUNA_HOST"
echo "LUNA_PORT=$LUNA_PORT"
