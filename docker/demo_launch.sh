#!/usr/bin/env bash
set -eo pipefail

HEADLESS="${HEADLESS:-false}"
CAMERA_VIEW="${CAMERA_VIEW:-true}"
WORLD="${WORLD:-k1_arena}"
DEMO_MODE="${DEMO_MODE:-walk}"
DEMO_VX="${DEMO_VX:-0.4}"
DEMO_VY="${DEMO_VY:-0.0}"
DEMO_WZ="${DEMO_WZ:-0.0}"
ENABLE_BRAIN="${ENABLE_BRAIN:-false}"
ROBOT_NS="${ROBOT_NS:-robot}"
USE_FASTDDS_SHM="${USE_FASTDDS_SHM:-true}"

PIDS=()
CLEANING_UP=0

cleanup() {
    if [[ "${CLEANING_UP}" -eq 1 ]]; then
        return
    fi
    CLEANING_UP=1
    echo ""
    echo "[demo_launch] Arresto pulito dei nodi ROS 2 e di Gazebo..."

    for ((i = ${#PIDS[@]} - 1; i >= 0; i--)); do
        pid="${PIDS[i]}"
        if kill -0 "${pid}" 2>/dev/null; then
            kill -INT "${pid}" 2>/dev/null || true
        fi
    done

    sleep 1.5

    for ((i = ${#PIDS[@]} - 1; i >= 0; i--)); do
        pid="${PIDS[i]}"
        if kill -0 "${pid}" 2>/dev/null; then
            kill -TERM "${pid}" 2>/dev/null || true
        fi
    done

    pkill -TERM -f "gz sim" 2>/dev/null || true
    wait 2>/dev/null || true
    echo "[demo_launch] Arresto completato."
}

trap cleanup INT TERM EXIT

cd /workspace

echo "=== Booster K1 — Demo Orchestrator ==="
echo "  DEMO_MODE       : ${DEMO_MODE}"
echo "  HEADLESS        : ${HEADLESS}"
echo "  CAMERA_VIEW     : ${CAMERA_VIEW}"
echo "  WORLD           : ${WORLD}"
echo "  DEMO_VX/VY/WZ   : ${DEMO_VX} / ${DEMO_VY} / ${DEMO_WZ}"
echo "  ENABLE_BRAIN    : ${ENABLE_BRAIN}"
echo "  ROBOT_NS        : ${ROBOT_NS}"
echo "  USE_FASTDDS_SHM : ${USE_FASTDDS_SHM}"
echo "  OVERLAY ATTIVO  : $([[ -f /workspace/install/setup.bash ]] && echo '/workspace/install' || echo '/opt/booster_ws/install (prebuilt)')"
echo "======================================="

if ! python -c "from booster_k1_interfaces.msg import Percepts; assert hasattr(Percepts(), 'front_dead_end')" 2>/dev/null; then
    echo "[demo_launch] Aggiornamento rapido pacchetti ROS 2 (booster_k1_interfaces, booster_k1_sim)..."
    colcon build --symlink-install --packages-select booster_k1_interfaces booster_k1_sim
    set +u
    source /workspace/install/setup.bash
    set -u
fi

wait_for_ros_node() {
    local target_node="$1"
    local max_wait="$2"
    local elapsed=0

    while [[ "${elapsed}" -lt "${max_wait}" ]]; do
        if ros2 node list 2>/dev/null | grep -qx "${target_node}"; then
            echo "[demo_launch] Nodo pronto: ${target_node} (${elapsed}s)"
            return 0
        fi
        sleep 1
        elapsed=$((elapsed + 1))
    done

    echo "[demo_launch] AVVISO: timeout attesa nodo ${target_node} (${max_wait}s), proseguo..."
    return 0
}

SIM_ROB_BOOT='
import sys
import numpy as np
sys.path.insert(0, "/workspace")
import robot_agent as ra
ra._projected_gravity_from_xyzw(0.0, 0.0, 0.0, 1.0)
ra._pd_torques(
    ra.DEFAULT_JOINT_POS,
    ra.DEFAULT_JOINT_POS,
    np.zeros(22, dtype=np.float32),
    ra.KP,
    ra.KD,
    ra.EFFORT_LIMIT,
)
print("[demo_launch] Kernel Numba pre-riscaldati in memoria.", flush=True)
import sim_rob
sim_rob.main()
'

# 1. Start SIM_ROB FIRST (with in-process Numba warm-up) so the biped is actively
#    supported from the very first /joint_states packet after Gazebo spawns it.
if [[ "${DEMO_MODE}" == "stand" ]]; then
    echo "[1/3] Avvio sim_rob.py --no-rl (postura eretta PD a 500 Hz)..."
    python -c "${SIM_ROB_BOOT}" --no-rl --namespace "${ROBOT_NS}" &
    PIDS+=("$!")
    wait_for_ros_node "/${ROBOT_NS}/sim_rob_node" 25
else
    echo "[1/3] Avvio sim_rob.py (camminata RL k1_walk.onnx @ 50 Hz + PD @ 500 Hz)..."
    python -c "${SIM_ROB_BOOT}" --namespace "${ROBOT_NS}" &
    PIDS+=("$!")
    wait_for_ros_node "/${ROBOT_NS}/sim_rob_node" 25

    # 2. Start Middle layer (Perceptor)
    if [[ "${ENABLE_BRAIN}" == "true" || "${DEMO_MODE}" == "full" ]]; then
        echo "[2/3] Avvio perceptor.py (in ascolto di brain.py su /${ROBOT_NS}/commands)..."
        python /workspace/perceptor.py --namespace "${ROBOT_NS}" &
        PIDS+=("$!")
        wait_for_ros_node "/${ROBOT_NS}/perceptor_node" 15

        echo "[2b/3] Avvio brain.py --namespace ${ROBOT_NS}..."
        python /workspace/brain.py --namespace "${ROBOT_NS}" &
        PIDS+=("$!")
        wait_for_ros_node "/${ROBOT_NS}/brain_node" 10
    else
        echo "[2/3] Avvio perceptor.py --vx ${DEMO_VX} --vy ${DEMO_VY} --wz ${DEMO_WZ}..."
        python /workspace/perceptor.py \
            --namespace "${ROBOT_NS}" \
            --vx "${DEMO_VX}" \
            --vy "${DEMO_VY}" \
            --wz "${DEMO_WZ}" &
        PIDS+=("$!")
        wait_for_ros_node "/${ROBOT_NS}/perceptor_node" 15
    fi
fi

# 3. Start Gazebo Sim 10 + ros_gz bridges + controller spawners
if [[ "${HEADLESS}" != "true" && "${CAMERA_VIEW}" == "true" ]]; then
    if ! ros2 pkg executables booster_k1_sim 2>/dev/null | grep -q "k1_camera_viewer.py"; then
        echo "[demo_launch] AVVISO: k1_camera_viewer.py non presente nell'overlay attivo. Esegui './scripts/docker_run.sh colcon'."
    fi
fi
echo "[3/3] Avvio Gazebo Sim 10 (booster_k1_sim/bringup.launch.py)..."
ros2 launch booster_k1_sim bringup.launch.py \
    headless:="${HEADLESS}" \
    camera_view:="${CAMERA_VIEW}" \
    world:="${WORLD}" \
    namespace:="${ROBOT_NS}" \
    use_fastdds_shm:="${USE_FASTDDS_SHM}" &
GZ_PID="$!"
PIDS+=("${GZ_PID}")

# Wait on Gazebo launch so Ctrl+C / SIGTERM triggers trap cleanup immediately.
wait "${GZ_PID}"
