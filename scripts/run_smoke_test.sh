#!/usr/bin/env bash
# Run an isolated headless end-to-end smoke test of the ig_slam_bringup base stack.
# Usage: ./scripts/run_smoke_test.sh [house|world]
set -euo pipefail

WORLD="${1:-house}"
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

docker compose -f "${REPO_ROOT}/docker-compose.yml" run --rm -T \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}" \
  -e LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}" \
  dev \
  bash -c "
    set -euo pipefail
    if [ ! -f /ws/install/setup.bash ]; then
      colcon build --symlink-install
      source /ws/install/setup.bash
    fi

    echo \"=== Smoke test: TURTLEBOT3_MODEL=\${TURTLEBOT3_MODEL}, world=${WORLD} ===\"
    setsid ros2 launch ig_slam_bringup base.launch.py \
      headless:=true use_rviz:=false world:=${WORLD} \
      >/tmp/base_launch.log 2>&1 &
    LAUNCH_PGID=\$!

    cleanup() {
      kill -TERM -\${LAUNCH_PGID} 2>/dev/null || true
      sleep 2
      kill -KILL -\${LAUNCH_PGID} 2>/dev/null || true
    }
    trap cleanup EXIT

    set +e
    python3 /ws/scripts/verify_base.py
    STATUS=\$?
    set -e

    if [ \${STATUS} -ne 0 ]; then
      echo '=== base.launch.py log tail ==='
      tail -n 80 /tmp/base_launch.log
    fi
    exit \${STATUS}
  "
