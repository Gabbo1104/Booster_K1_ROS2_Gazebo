#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
cd "$ROOT_DIR"

echo "=== Bootstrap Booster_K1_ROS2_Gazebo ==="

if [[ ! -f /opt/ros/lyrical/setup.bash ]]; then
  echo "ERRORE: /opt/ros/lyrical/setup.bash non trovato. Installa ROS 2 Lyrical prima di continuare." >&2
  exit 1
fi

if [[ ! -x /usr/bin/python3.14 ]]; then
  echo "ERRORE: /usr/bin/python3.14 non trovato. ROS 2 Lyrical richiede Python 3.14." >&2
  exit 1
fi

UV_BIN="$(command -v uv || true)"
if [[ -z "$UV_BIN" && -x "$HOME/.local/bin/uv" ]]; then
  UV_BIN="$HOME/.local/bin/uv"
fi
if [[ -z "$UV_BIN" ]]; then
  echo "ERRORE: 'uv' non trovato. Installalo con:" >&2
  echo "  curl -LsSf https://astral.sh/uv/install.sh | sh" >&2
  exit 1
fi

echo "[1/4] Creazione .venv con Python 3.14 (--system-site-packages)..."
"$UV_BIN" venv --python /usr/bin/python3.14 --system-site-packages --clear .venv

echo "[2/4] Installazione dipendenze Python da requirements.txt..."
"$UV_BIN" pip install --python .venv/bin/python -r requirements.txt

echo "[3/4] Verifica import ROS 2 Lyrical + librerie Python..."
set +u
source /opt/ros/lyrical/setup.bash
set -u
.venv/bin/python -c "
import rclpy, cv2, cv_bridge, pinocchio, onnxruntime, numba, py_trees, fastapi
print('Import verificati con successo!')
"

echo "[4/4] Controllo pacchetti ROS 2 in src/..."
if find src -maxdepth 2 -name "package.xml" | grep -q .; then
  set +u
  source .venv/bin/activate
  set -u
  colcon build --symlink-install
  echo "Build ROS 2 completata! Ricorda: source install/setup.bash"
else
  echo "Nessun package.xml ancora presente in src/ (i pacchetti ROS 2 verranno creati dalla Fase 2)."
fi

echo ""
echo "Setup completato! In ogni nuovo terminale esegui:"
echo "  source /opt/ros/lyrical/setup.bash"
echo "  source .venv/bin/activate"
echo "  source install/setup.bash"
echo "  export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST"
