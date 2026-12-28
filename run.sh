#!/usr/bin/env bash
# model-crafter on this machine: a STEP assembly in the browser, made into a robot (URDF).
#
#   ./run.sh                          the reBot B601-DM's STEP, output in ~/model-crafter-out/rebot_dm, http://127.0.0.1:8300
#   ./run.sh ARM.step                 another STEP (output: ~/model-crafter-out/<file>)
#   ./run.sh ARM.step OUT_DIR 8301    another output folder and port
#   HOST=0.0.0.0 ALLOWED=name.example.com ./run.sh ...   reached from elsewhere (a tunnel, a reverse proxy)
#
# Where things are (set one to use another; otherwise the first that is there):
#   WEBUI            waxz/viser-webui                    viser-webui beside this repository
#   VENV             the Python environment              ~/.venv-mujoco4, ~/.venv
#   STUDIO           robot-studio (world-studio)         robot_studio-commands, world-studio beside this repository
#   STUDIO_EXAMPLES  where Export to Studio writes       STUDIO/examples
#   SOLIDCRAFT_WEB   SolidCraft's web editor             vendor/solidcraft-web, STUDIO/worldstudio/vendor/solidcraft
set -euo pipefail

first() { local d; for d in "$@"; do [ ! -e "$d" ] || { echo "$d"; return; }; done; }   # the first path that is there, or nothing

REPO=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)   # this repository
DEV=$(dirname "$REPO")
WEBUI=${WEBUI:-$DEV/viser-webui}                       # the HTML panel + viser on one port
VENV=${VENV:-$(first "$HOME/.venv-mujoco4" "$HOME/.venv")}   # Python 3.12 with viser, trimesh, cadquery-ocp (OCP), mujoco, pinocchio
STUDIO=${STUDIO:-$(first "$DEV/robot_studio-commands" "$DEV/world-studio")}
[ -d "$WEBUI/src" ] || { echo "no viser-webui in $WEBUI: git clone https://github.com/waxz/viser-webui there, or set WEBUI" >&2; exit 1; }
[ -f "$VENV/bin/activate" ] || { echo "no Python environment in '$VENV': set VENV" >&2; exit 1; }

if [ -n "${1:-}" ]; then
  STEP=$1; NAME=$(basename "${STEP%.*}")
else
  DM=hardware/reBot_B601_DM/reBot_B601_DM_v1.1_20260625.step; NAME=rebot_dm
  STEP=$(first "$HOME/dev/robot_world/data/cad/reBot-DevArm/$DM" "$STUDIO/research/papers/cad_files/rebot/$DM")
  [ -n "$STEP" ] || { echo "the reBot B601-DM's STEP is not on this machine: name one, $0 ARM.step" >&2; exit 1; }
fi
OUT=${2:-$HOME/model-crafter-out/$NAME}
STEP=$(realpath -m "$STEP"); OUT=$(realpath -m "$OUT")   # (relative ones: from where the script is started)
PORT=${3:-8300}
HOST=${HOST:-127.0.0.1}

cd "$REPO"
# shellcheck disable=SC1091
set +u   # (an activate script may read variables that are not set)
source "$VENV/bin/activate"
set -u
export PYTHONPATH="$REPO/src:$WEBUI/src${PYTHONPATH:+:$PYTHONPATH}"
export OMP_NUM_THREADS=${OMP_NUM_THREADS:-4}  # (meshing and MuJoCo: leave cores for the rest of the machine)

# SolidCraft's command line (exact masses): python tools/get_solidcraft.py --cli puts it in vendor/; without it the own engine is used
if [ -x "$REPO/vendor/solidcraft-cli/solidcraft-cli" ]; then
  export SOLIDCRAFT_CLI="$REPO/vendor/solidcraft-cli/solidcraft-cli"
fi

# robot-studio's examples workspace: Export → Export to Studio writes a project there (a folder model-crafter wrote, or a new one)
if [ -n "$STUDIO" ]; then
  export STUDIO_EXAMPLES=${STUDIO_EXAMPLES:-$STUDIO/examples}
  # SolidCraft's web editor: this repository's own, else the studio's copy
  if [ -z "${SOLIDCRAFT_WEB:-}" ] && [ ! -e "$REPO/vendor/solidcraft-web" ] && [ -d "$STUDIO/worldstudio/vendor/solidcraft" ]; then
    export SOLIDCRAFT_WEB="$STUDIO/worldstudio/vendor/solidcraft"
  fi
fi

[ -f "$STEP" ] || { echo "no such STEP file: $STEP" >&2; exit 1; }
mkdir -p "$OUT"
echo "model-crafter: $STEP -> $OUT  (http://$HOST:$PORT)"
exec python -m model_crafter "$STEP" --out "$OUT" --host "$HOST" --port "$PORT" ${ALLOWED:+--allowed-hosts "$ALLOWED"}
