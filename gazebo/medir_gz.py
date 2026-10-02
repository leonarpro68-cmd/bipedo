#!/usr/bin/python3
"""Mide la politica en Gazebo igual que medir_politica.py en mjlab.

Con Gazebo corriendo (./simular.sh o ./simular.sh -s), en otra terminal:
  python3 medir_gz.py
Usa el Python del sistema (python3-gz-transport13), no el env conda.
Convencion del robot: adelante = +x de cmd_vel (el plugin lo pasa al -x del modelo).
"""

import threading
import time

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.float_v_pb2 import Float_V
from gz.msgs10.twist_pb2 import Twist
from gz.msgs10.world_control_pb2 import WorldControl
from gz.transport13 import Node

ARRANQUE, MEDIDA = 100, 400  # mensajes de estado a 50 Hz de tiempo simulado: 2 s y 8 s
COMANDOS = [  # (nombre, adelante, izquierda, giro)
  ("adelante 0.35", 0.35, 0.0, 0.0),
  ("adelante 0.20", 0.20, 0.0, 0.0),
  ("atras    0.20", -0.20, 0.0, 0.0),
  ("lateral  0.15", 0.0, 0.15, 0.0),
  ("giro     0.80", 0.0, 0.0, 0.8),
  ("quieto",        0.0, 0.0, 0.0),
]

nodo = Node()
pub = nodo.advertise("/bipedo/cmd_vel", Twist)
muestras, lock = [], threading.Lock()


def al_estado(m: Float_V):
  with lock:
    muestras.append(list(m.data))


nodo.subscribe(Float_V, "/bipedo/estado", al_estado)


def reiniciar():
  req = WorldControl()
  req.reset.all = True
  nodo.request("/world/bipedo/control", req, WorldControl, Boolean, 3000)
  time.sleep(0.3)


def enviar(vx, vy, wz):
  t = Twist()
  t.linear.x, t.linear.y, t.angular.z = vx, vy, wz
  pub.publish(t)


for nombre, vx, vy, wz in COMANDOS:
  reiniciar()
  with lock:
    muestras.clear()
  while True:
    enviar(vx, vy, wz)
    time.sleep(0.05)
    with lock:
      n = len(muestras)
    if n >= ARRANQUE + MEDIDA:
      break
  with lock:
    d = muestras[ARRANQUE:ARRANQUE + MEDIDA]
  if any(x[4] > 0 for x in d):
    print(f"  {nombre}: SE CAYO")
    continue
  media = lambda xs: sum(xs) / len(xs)  # noqa: E731
  v = (media([x[0] for x in d]), media([x[1] for x in d]))
  p2 = vx * vx + vy * vy
  sigue = (v[0] * vx + v[1] * vy) / p2 * 100 if p2 else float("nan")
  print(f"  {nombre}: v=({v[0]:+.3f},{v[1]:+.3f})  sigue={sigue:5.1f}%  "
        f"|wz|={media([abs(x[2]) for x in d]):.3f}  wz={media([x[2] for x in d]):+.3f}  z={d[-1][3]:.3f}",
        flush=True)
enviar(0, 0, 0)
