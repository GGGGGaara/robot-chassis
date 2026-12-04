#!/usr/bin/env bash
# Source after ros_env.sh. Load the generated team interface if configured.
if [[ -n "${TRACER_TEAM_SETUP:-}" ]]; then
  if [[ ! -f "$TRACER_TEAM_SETUP" ]]; then
    echo 'TRACER_TEAM_SETUP must point to the installed classroom_interfaces setup.bash' >&2
    return 2
  fi
  source "$TRACER_TEAM_SETUP"
fi

if ! python -c 'from classroom_interfaces.action import Navigate'; then
  echo 'Install the team classroom_interfaces package and set TRACER_TEAM_SETUP. See docs/team/TASK2_RELEASE.md.' >&2
  return 2
fi

if ! ros2 pkg executables tracer_bringup | awk '$2 == "nav2_adapter" { found = 1 } END { exit !found }'; then
  echo 'Rebuild tracer_bringup from this checkout using tracer_navigation/build_ros2.sh.' >&2
  return 2
fi
