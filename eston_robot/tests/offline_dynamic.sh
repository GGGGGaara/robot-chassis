#!/usr/bin/env bash
# Offline only. Source ROS Humble, classroom_interfaces and tracer_bringup first.
set -eo pipefail
cd "$(dirname "$0")/.."
out="${1:?provide new output directory}"
mkdir "$out"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-83}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONPATH="$PWD:$PYTHONPATH"
ros2 launch nav2/eston_nav.launch.py mode:=offline optimistic_planning:=true test_clock:=true > "$out/launch.log" 2>&1 &
pid=$!
cleanup() {
    kill -TERM "$pid" 2>/dev/null || true
    wait "$pid" 2>/dev/null || true
}
trap cleanup EXIT
timeout 135s python3 tests/ros_nav2_closed_loop.py --dynamic --test-clock --reports "$out" 2>&1 | tee "$out/closed-loop.log"
