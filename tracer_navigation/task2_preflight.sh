#!/usr/bin/env bash
# Optional read-only diagnostics. Does not prepare CAN, change routes or launch ROS.
set -eo pipefail
TASK_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$TASK_DIR/ros_env.sh"
if [[ -f "${TRACER_TEAM_SETUP:-}" ]]; then
  source "$TRACER_TEAM_SETUP"
fi
exec "$TASK_DIR/.ros_venv/bin/python" "$TASK_DIR/task2_preflight.py" "$@"
