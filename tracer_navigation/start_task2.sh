#!/usr/bin/env bash
# One task-2 process tree; default preview is incapable of driving hardware.
set -eo pipefail
TASK_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$TASK_DIR/project_env.sh"
unset TRACER_LIVE_PREVIEW_MOUNT TRACER_LIVE_FRONTIERS
live=false
if [[ "${1:-}" == --live-map ]]; then
  live=true
  shift
  if [[ "${1:-}" == --explore ]]; then
    export TRACER_LIVE_FRONTIERS=true
    shift
  fi
fi
case "${1:---preview}" in
  --check)
    if ! $live; then
      exec bash "$TASK_DIR/task2_preflight.sh" "${@:2}"
    fi
    if (( $# != 1 )); then
      echo '--live-map --check takes no additional arguments' >&2
      exit 2
    fi
    drive=false ;;
  --preview) drive=false ;;
  --execute) drive=true ;;
  *) echo 'Usage: start_task2.sh [--live-map [--explore]] [--preview|--execute] or --check [--output NEW_REPORT.json]'; exit 2 ;;
esac
if [[ "${2:-}" == --mount-preview ]]; then
  if ! $live || [[ "$1" != --preview || $# -ne 3 || ! -f "$3" ]]; then
    echo '--mount-preview requires --live-map --preview and an existing JSON estimate' >&2
    exit 2
  fi
  export TRACER_LIVE_PREVIEW_MOUNT="$(realpath "$3")"
elif [[ "${1:-}" != --check ]] && (( $# > 1 )); then
  echo 'Unexpected arguments to start_task2.sh' >&2
  exit 2
fi
if $live; then
  mkdir -p "$TRACER_RUNTIME_ROOT"
  export TRACER_LIVE_SESSION_DIR="$(mktemp -d "$TRACER_RUNTIME_ROOT/live_map.XXXXXX")"
else
  unset TRACER_LIVE_SESSION_DIR
fi
if [[ "${1:-}" == --check ]]; then
  source "$TASK_DIR/ros_env.sh"
  source "$TASK_DIR/task2_ros_env.sh"
  "$TASK_DIR/.ros_venv/bin/python" "$TASK_DIR/generate_config.py"
  exec bash "$TASK_DIR/../realtime_mapping_usage/start_fixed_map_relocalization.sh" --live-map --check
fi
exec bash "$TASK_DIR/start_ros2.sh" task2:=true enable_drive:="$drive"
