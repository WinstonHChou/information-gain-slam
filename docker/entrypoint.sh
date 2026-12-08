#!/usr/bin/env bash
set -e

# Load shared defaults from turtlebot3.env before sourcing ROS 2 setup scripts,
# without clobbering any overrides passed by docker compose / docker run -e.
ENV_FILE="/ws/docker/turtlebot3.env"
[ -f "${ENV_FILE}" ] || ENV_FILE="/etc/turtlebot3.env"
if [ -f "${ENV_FILE}" ]; then
    while IFS='=' read -r key value; do
        [[ -z "${key}" || "${key}" =~ ^[[:space:]]*# ]] && continue
        if [ -z "${!key+x}" ]; then
            export "${key}=${value}"
        fi
    done < "${ENV_FILE}"
fi

# Fallback when container is run without bind-mounting /ws
if [ "${CYCLONEDDS_URI:-}" = "file:///ws/docker/cyclonedds.xml" ] && [ ! -f "/ws/docker/cyclonedds.xml" ]; then
    export CYCLONEDDS_URI="file:///etc/cyclonedds.xml"
fi

source "/opt/ros/${ROS_DISTRO}/setup.bash"

if [ -f "/ws/install/setup.bash" ]; then
    source "/ws/install/setup.bash"
fi

exec "$@"
