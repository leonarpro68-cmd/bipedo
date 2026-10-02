#!/usr/bin/env bash
# Instala unitree_rl_mjlab + el bipedo. Uso:  bash instalar.sh  [carpeta_destino]
# Requiere: Ubuntu 22.04/24.04, GPU NVIDIA con driver >= 550, conda.
set -euo pipefail
AQUI="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DEST="${1:-$HOME/unitree_rl_mjlab}"
COMMIT=1425b15f73bd4095f0df53709d7c389c3eb9e790   # version probada (13-04-2026)

if [ ! -d "$DEST/.git" ]; then
  git clone https://github.com/unitreerobotics/unitree_rl_mjlab.git "$DEST"
fi
cd "$DEST"
git checkout -q "$COMMIT" || echo "AVISO: no pude fijar el commit $COMMIT, sigo con la version actual"

# Copiar el robot y la tarea
cp -r "$AQUI/overlay/src/." "$DEST/src/"
if ! grep -q "get_bipedo_robot_cfg" src/assets/robots/__init__.py; then
  cat >> src/assets/robots/__init__.py <<'PY'

from .bipedo.bipedo_constants import (
  BIPEDO_ACTION_SCALE as BIPEDO_ACTION_SCALE,
)
from .bipedo.bipedo_constants import (
  get_bipedo_robot_cfg as get_bipedo_robot_cfg,
)
PY
fi

# Dependencias. mujoco y warp se fijan: con las ultimas versiones mjlab 1.2.0 no arranca
# (AttributeError: mjENBL_MULTICCD).
pip install -e .
pip install "mujoco==3.5.0" "warp-lang==1.12.0"

python scripts/list_envs.py --keyword Bipedo
echo
echo "Listo. Para entrenar:"
echo "  cd $DEST && python scripts/train.py Bipedo-Flat --env.scene.num-envs=4096"
