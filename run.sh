#!/usr/bin/env bash
# model-crafter on this machine (w1): a STEP assembly in the browser, made into a robot (URDF).
#
#   ./run.sh                          the reBot B601-DM's STEP, output in ~/model-crafter-out/rebot_dm, http://127.0.0.1:8300
#   ./run.sh ARM.step                 another STEP (output: ~/model-crafter-out/<file>)
#   ./run.sh ARM.step OUT_DIR 8301    another output folder and port
#   HOST=0.0.0.0 ALLOWED=name.example.com ./run.sh ...   reached from elsewhere (a tunnel, a reverse proxy)
set -euo pipefail

REPO=/mnt/disk-1/dev/model-crafter            # this repository
WEBUI=/mnt/disk-1/dev/viser-webui             # waxz/viser-webui (the HTML panel + viser on one port)
VENV=$HOME/.venv-mujoco4                      # Python 3.12 with viser, trimesh, cadquery-ocp (OCP), mujoco, pinocchio

if [ -n "${1:-}" ]; then
  STEP=$1; NAME=$(basename "${STEP%.*}")
else
  STEP=$HOME/dev/robot_world/data/cad/reBot-DevArm/hardware/reBot_B601_DM/reBot_B601_DM_v1.1_20260625.step; NAME=rebot_dm
fi
OUT=${2:-$HOME/model-crafter-out/$NAME}
PORT=${3:-8300}
HOST=${HOST:-127.0.0.1}

cd "$REPO"
# shellcheck disable=SC1091
source "$VENV/bin/activate"
export PYTHONPATH="$REPO/src:$WEBUI/src${PYTHONPATH:+:$PYTHONPATH}"
export OMP_NUM_THREADS=${OMP_NUM_THREADS:-4}  # (meshing and MuJoCo: leave cores for the rest of the machine)

# SolidCraft's command line (exact masses): python tools/get_solidcraft.py --cli puts it in vendor/; without it the own engine is used
if [ -x "$REPO/vendor/solidcraft-cli/solidcraft-cli" ]; then
  export SOLIDCRAFT_CLI="$REPO/vendor/solidcraft-cli/solidcraft-cli"
fi

# robot-studio's examples workspace: Export → Export to Studio writes a project there (a folder model-crafter wrote, or a new one)
export STUDIO_EXAMPLES=${STUDIO_EXAMPLES:-/mnt/disk-1/dev/robot_studio-commands/examples}

[ -f "$STEP" ] || { echo "no such STEP file: $STEP" >&2; exit 1; }
mkdir -p "$OUT"
echo "model-crafter: $STEP -> $OUT  (http://$HOST:$PORT)"
exec python -m model_crafter "$STEP" --out "$OUT" --host "$HOST" --port "$PORT" ${ALLOWED:+--allowed-hosts "$ALLOWED"}
