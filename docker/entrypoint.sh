#!/usr/bin/env bash
set -e

# Source ROS 2 Lyrical, container virtualenv, and colcon overlays (with set +u
# because ament setup scripts reference unset variables such as AMENT_TRACE_SETUP_FILES).
set +u
if [[ -f /opt/ros/lyrical/setup.bash ]]; then
    source /opt/ros/lyrical/setup.bash
fi
if [[ -f /opt/booster_venv/bin/activate ]]; then
    source /opt/booster_venv/bin/activate
fi
if [[ -f /opt/booster_ws/install/setup.bash ]]; then
    source /opt/booster_ws/install/setup.bash
fi
if [[ -f /workspace/install/setup.bash ]]; then
    source /workspace/install/setup.bash
fi
set -u

export BOOSTER_K1_ENV_LOADED=1
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"

# Align FastDDS Shared Memory profile across Gazebo and all Python nodes.
if [[ "${USE_FASTDDS_SHM:-true}" != "false" && -z "${FASTDDS_DEFAULT_PROFILES_FILE:-}" ]]; then
    if [[ -f /workspace/src/booster_k1_sim/config/fastdds_shm.xml ]]; then
        export FASTDDS_DEFAULT_PROFILES_FILE=/workspace/src/booster_k1_sim/config/fastdds_shm.xml
    elif [[ -f /opt/booster_ws/install/booster_k1_sim/share/booster_k1_sim/config/fastdds_shm.xml ]]; then
        export FASTDDS_DEFAULT_PROFILES_FILE=/opt/booster_ws/install/booster_k1_sim/share/booster_k1_sim/config/fastdds_shm.xml
    fi
fi

# Ensure Numba cache and Qt runtime directories exist and are writable.
mkdir -p "${NUMBA_CACHE_DIR:-/tmp/numba_cache}"
if [[ -z "${XDG_RUNTIME_DIR:-}" ]]; then
    export XDG_RUNTIME_DIR=/tmp/runtime-ubuntu
    mkdir -p "${XDG_RUNTIME_DIR}"
    chmod 700 "${XDG_RUNTIME_DIR}"
fi

exec "$@"
