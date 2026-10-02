#!/usr/bin/env bash
# Abre Gazebo con el bipedo caminando con policy.onnx.
#   ./simular.sh            -> con interfaz grafica
#   ./simular.sh -s         -> sin interfaz (servidor solo)
# Comandos de velocidad: panel "Teleop" de la GUI, ./teclado.py, o
#   gz topic -t /bipedo/cmd_vel -m gz.msgs.Twist -p 'linear: {x: 0.25}'
set -e
AQUI="$(cd "$(dirname "$0")" && pwd)"
unset PYTHONPATH   # el de ROS/workspaces no hace falta y ensucia (ver ESTADO.md)
export GZ_SIM_RESOURCE_PATH="$AQUI/modelo${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$AQUI/plugin/build${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
[ -f "$AQUI/plugin/build/libBipedoPolicy.so" ] || {
  cmake -S "$AQUI/plugin" -B "$AQUI/plugin/build" -DCMAKE_BUILD_TYPE=Release && cmake --build "$AQUI/plugin/build"; }
exec gz sim -r "$@" "$AQUI/mundo/bipedo.sdf"
