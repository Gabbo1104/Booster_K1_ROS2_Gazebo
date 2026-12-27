#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
cd "${ROOT_DIR}"

usage() {
    cat <<'EOF'
Uso: ./scripts/docker_run.sh <comando> [opzioni]

Comandi disponibili:
  build                          Costruisce l'immagine Docker booster-k1-ros2:lyrical
  demo [opzioni]                 Avvia simulatore Gazebo Sim 10 + nodi ROS 2 (valutazione/demo)
      --headless                 Avvia Gazebo senza finestra grafica GUI
      --no-camera-view           Non aprire le due finestre live RGB e Depth
      --labyrinth                Usa la mappa labirinto complesso (k1_labyrinth.sdf)
      --world NOME               Nome/alias o path SDF della mappa (default: k1_arena)
      --stand                    Solo postura eretta PD (sim_rob.py --no-rl)
      --full                     Avvia anche brain.py (modalita' Fase 6)
      --vx VAL                   Velocita' forward per Perceptor in modalita' walk (default: 0.4)
  test                           Esegue ruff, check URDF/SDF e tutti i 24 test pytest in Docker
  dev                            Avvia il container persistente 'dev' e apre una shell bash
  shell                          Apre un terminale bash nel container attivo (demo o dev)
  colcon                         Esegue 'colcon build --symlink-install' in /workspace
  down [--clean]                 Ferma i container (--clean rimuove anche i volumi colcon)
  -h, --help                     Mostra questo messaggio di aiuto

Esempi:
  ./scripts/docker_run.sh build
  ./scripts/docker_run.sh demo
  ./scripts/docker_run.sh demo --headless --stand
  ./scripts/docker_run.sh shell
  ./scripts/docker_run.sh test
EOF
}

if [[ $# -eq 0 ]]; then
    usage
    exit 0
fi

COMMAND="$1"
shift

case "${COMMAND}" in
    -h|--help|help)
        usage
        exit 0
        ;;
esac

# Verify Docker & Docker Compose availability
if ! command -v docker >/dev/null 2>&1; then
    echo "ERRORE: 'docker' non trovato su questa macchina." >&2
    echo "Installalo seguendo la guida ufficiale: https://docs.docker.com/engine/install/" >&2
    echo "Su Ubuntu/Debian puoi usare:" >&2
    echo "  curl -fsSL https://get.docker.com | sh" >&2
    echo "  sudo usermod -aG docker \$USER" >&2
    exit 1
fi

if ! docker compose version >/dev/null 2>&1; then
    echo "ERRORE: plugin 'docker compose' (v2) non trovato." >&2
    echo "Installa docker-compose-plugin oppure Docker Desktop aggiornato." >&2
    exit 1
fi

# Detect OS/GPU override files dynamically
COMPOSE_ARGS=(-f docker-compose.yml)
DETECTED_PROFILE="fallback-software"

detect_dri_gids() {
    local video_gid="44"
    local render_gid="992"
    local card_dev render_dev

    for card_dev in /dev/dri/card*; do
        if [[ -e "${card_dev}" ]]; then
            video_gid="$(stat -c '%g' "${card_dev}")"
            break
        fi
    done

    for render_dev in /dev/dri/renderD*; do
        if [[ -e "${render_dev}" ]]; then
            render_gid="$(stat -c '%g' "${render_dev}")"
            break
        fi
    done

    export VIDEO_GID="${video_gid}"
    export RENDER_GID="${render_gid}"
}

configure_compose_profile() {
    local headless_flag="${1:-false}"

    if [[ -e /dev/dxg && -d /mnt/wslg ]]; then
        COMPOSE_ARGS+=(-f docker/compose.wsl2.yml)
        DETECTED_PROFILE="windows-wsl2-d3d12"
    elif command -v nvidia-smi >/dev/null 2>&1 && docker info 2>/dev/null | grep -qi nvidia; then
        COMPOSE_ARGS+=(-f docker/compose.linux-gpu.yml -f docker/compose.nvidia.yml)
        detect_dri_gids
        DETECTED_PROFILE="linux-nvidia"
        if [[ "${headless_flag}" != "true" && -n "${DISPLAY:-}" ]]; then
            xhost +local:docker >/dev/null 2>&1 || true
        fi
    elif [[ -d /dev/dri ]]; then
        COMPOSE_ARGS+=(-f docker/compose.linux-gpu.yml)
        detect_dri_gids
        DETECTED_PROFILE="linux-mesa-gpu"
        if [[ "${headless_flag}" != "true" && -n "${DISPLAY:-}" ]]; then
            xhost +local:docker >/dev/null 2>&1 || true
        fi
    else
        export LIBGL_ALWAYS_SOFTWARE=1
        DETECTED_PROFILE="cpu-software-fallback"
        if [[ "$(uname -s)" == "Darwin" || -z "${DISPLAY:-}" ]]; then
            if [[ "${headless_flag}" != "true" ]]; then
                echo "[docker_run] AVVISO: nessuna GPU Linux/WSL2 o DISPLAY rilevato ($(uname -s))."
                echo "[docker_run] Uso rendering software e attivo automaticamente HEADLESS=true."
                export HEADLESS=true
            fi
        fi
    fi
}

EXEC_TTY_FLAGS=()
if [[ -t 0 && -t 1 ]]; then
    EXEC_TTY_FLAGS=(-it)
fi

case "${COMMAND}" in
    build)
        docker compose -f docker-compose.yml build "$@"
        ;;

    demo)
        DEMO_HEADLESS="${HEADLESS:-false}"
        CAMERA_VIEW_VAL="${CAMERA_VIEW:-true}"
        WORLD_VAL="${WORLD:-k1_arena}"
        DEMO_MODE_VAL="${DEMO_MODE:-walk}"
        DEMO_VX_VAL="${DEMO_VX:-0.4}"
        ENABLE_BRAIN_VAL="${ENABLE_BRAIN:-false}"

        while [[ $# -gt 0 ]]; do
            case "$1" in
                --headless)
                    DEMO_HEADLESS="true"
                    shift
                    ;;
                --no-camera-view)
                    CAMERA_VIEW_VAL="false"
                    shift
                    ;;
                --labyrinth)
                    WORLD_VAL="k1_labyrinth"
                    shift
                    ;;
                --world)
                    if [[ $# -lt 2 ]]; then
                        echo "ERRORE: --world richiede un nome o percorso SDF (es. --world k1_labyrinth)." >&2
                        exit 1
                    fi
                    WORLD_VAL="$2"
                    shift 2
                    ;;
                --world=*)
                    WORLD_VAL="${1#--world=}"
                    shift
                    ;;
                --stand)
                    DEMO_MODE_VAL="stand"
                    shift
                    ;;
                --full)
                    DEMO_MODE_VAL="full"
                    ENABLE_BRAIN_VAL="true"
                    shift
                    ;;
                --vx)
                    if [[ $# -lt 2 ]]; then
                        echo "ERRORE: --vx richiede un valore numerico (es. --vx 0.4)." >&2
                        exit 1
                    fi
                    DEMO_VX_VAL="$2"
                    shift 2
                    ;;
                --vx=*)
                    DEMO_VX_VAL="${1#--vx=}"
                    shift
                    ;;
                *)
                    echo "ERRORE: opzione sconosciuta per 'demo': $1" >&2
                    echo "Usa './scripts/docker_run.sh --help' per l'elenco delle opzioni." >&2
                    exit 1
                    ;;
            esac
        done

        export HEADLESS="${DEMO_HEADLESS}"
        export CAMERA_VIEW="${CAMERA_VIEW_VAL}"
        export WORLD="${WORLD_VAL}"
        export DEMO_MODE="${DEMO_MODE_VAL}"
        export DEMO_VX="${DEMO_VX_VAL}"
        export ENABLE_BRAIN="${ENABLE_BRAIN_VAL}"

        configure_compose_profile "${HEADLESS}"
        echo "[docker_run] Profilo rilevato: ${DETECTED_PROFILE}"
        echo "[docker_run] Modalita' demo: ${DEMO_MODE} (WORLD=${WORLD}, HEADLESS=${HEADLESS}, CAMERA_VIEW=${CAMERA_VIEW}, DEMO_VX=${DEMO_VX})"
        docker compose "${COMPOSE_ARGS[@]}" up --abort-on-container-exit demo
        ;;

    test)
        echo "[docker_run] Esecuzione ruff + validazione URDF/SDF + pytest (24 test ROS 2)..."
        docker compose -f docker-compose.yml run --rm test
        ;;

    dev)
        configure_compose_profile "${HEADLESS:-false}"
        echo "[docker_run] Profilo rilevato: ${DETECTED_PROFILE}"
        docker compose "${COMPOSE_ARGS[@]}" up -d dev
        docker exec "${EXEC_TTY_FLAGS[@]}" booster_k1_dev bash
        ;;

    shell)
        if docker ps --format '{{.Names}}' | grep -qx "booster_k1_demo"; then
            echo "[docker_run] Connessione al container attivo 'booster_k1_demo'..."
            docker exec "${EXEC_TTY_FLAGS[@]}" booster_k1_demo bash
        elif docker ps --format '{{.Names}}' | grep -qx "booster_k1_dev"; then
            echo "[docker_run] Connessione al container attivo 'booster_k1_dev'..."
            docker exec "${EXEC_TTY_FLAGS[@]}" booster_k1_dev bash
        else
            configure_compose_profile "${HEADLESS:-false}"
            echo "[docker_run] Nessun container attivo; avvio 'booster_k1_dev' (${DETECTED_PROFILE})..."
            docker compose "${COMPOSE_ARGS[@]}" up -d dev
            docker exec "${EXEC_TTY_FLAGS[@]}" booster_k1_dev bash
        fi
        ;;

    colcon)
        if docker ps --format '{{.Names}}' | grep -qx "booster_k1_dev"; then
            docker exec "${EXEC_TTY_FLAGS[@]}" booster_k1_dev /usr/local/bin/booster-entrypoint.sh bash -c "cd /workspace && colcon build --symlink-install"
        else
            docker compose -f docker-compose.yml run --rm dev bash -c "cd /workspace && colcon build --symlink-install"
        fi
        ;;

    down)
        CLEAN_VOLUMES="false"
        if [[ "${1:-}" == "--clean" ]]; then
            CLEAN_VOLUMES="true"
        elif [[ $# -gt 0 ]]; then
            echo "ERRORE: opzione sconosciuta per 'down': $1" >&2
            exit 1
        fi

        if [[ "${CLEAN_VOLUMES}" == "true" ]]; then
            docker compose -f docker-compose.yml down -v --remove-orphans
        else
            docker compose -f docker-compose.yml down --remove-orphans
        fi
        ;;

    *)
        echo "ERRORE: comando sconosciuto '${COMMAND}'." >&2
        usage >&2
        exit 1
        ;;
esac
