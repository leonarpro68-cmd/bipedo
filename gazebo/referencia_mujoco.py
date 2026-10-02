"""Corre policy.onnx en MuJoCo puro (sin mjlab) con el mismo pipeline que se usa en Gazebo.

Sirve de referencia para el sim2sim: si aqui camina y en Gazebo no, el problema es el
simulador o el modelo SDF, no las observaciones.

Uso (env conda unitree_rl_mjlab):
  python referencia_mujoco.py [policy.onnx] [--sin-armadura] [--retardo N] [--ver]

Frente del modelo = -x (ESTADO.md, camino 1): "adelante" es vx negativo.
"""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np
import onnxruntime as ort

REPO = Path.home() / "unitree_rl_mjlab"
XMLS = REPO / "src/assets/robots/bipedo/xmls"
RUN = REPO / "logs/rsl_rl/bipedo_velocity/2026-09-29_09-59-41"

SERVO = json.loads((XMLS / "servo_sts3215_12v.json").read_text())["mujoco"]
KP, KD = SERVO["kp"], SERVO["kd"]
TAU_SAT, V_MAX = SERVO["saturation_effort"], SERVO["velocity_limit"]
TAU_LIM = SERVO["effort_limit"]

ACTION_SCALE = 0.3
GAIT_PERIOD = 0.5
DT_FISICA = 0.005
DECIMATION = 4  # politica a 50 Hz
HOME = {"hip_pitch": 0.30, "knee": 0.60, "ankle_pitch": -0.30}

COMANDOS = [
  ("adelante 0.35", -0.35, 0.0, 0.0),
  ("adelante 0.20", -0.20, 0.0, 0.0),
  ("atras    0.20", +0.20, 0.0, 0.0),
  ("lateral  0.15", 0.0, -0.15, 0.0),
  ("giro     0.80", 0.0, 0.0, 0.8),
  ("quieto",        0.0, 0.0, 0.0),
]


def par_servo(q_obj, q, qd):
  """Mismo modelo que mjlab DcMotorActuator: PD + recta par-velocidad."""
  tau = KP * (q_obj - q) - KD * qd
  v = np.clip(qd, -V_MAX * (1 + TAU_LIM / TAU_SAT), V_MAX * (1 + TAU_LIM / TAU_SAT))
  tope = np.minimum(TAU_SAT * (1 - v / V_MAX), TAU_LIM)
  piso = np.maximum(TAU_SAT * (-1 - v / V_MAX), -TAU_LIM)
  return np.clip(tau, piso, tope)


def main() -> None:
  global DT_FISICA, DECIMATION
  ap = argparse.ArgumentParser()
  ap.add_argument("onnx", nargs="?", default=str(RUN / "policy.onnx"))
  ap.add_argument("--sin-armadura", action="store_true", help="armadura 0, como en Gazebo")
  ap.add_argument("--retardo", type=int, default=1, help="pasos de fisica de retardo del objetivo (0-2)")
  ap.add_argument("--dt", type=float, default=DT_FISICA, help="paso de fisica [s]")
  ap.add_argument("--friccion-tanh", action="store_true", help="friccion suavizada como en el plugin de Gazebo")
  ap.add_argument("--ver", action="store_true", help="abrir visor y caminar adelante")
  a = ap.parse_args()

  m = mujoco.MjModel.from_xml_path(str(XMLS / "scene_bipedo.xml"))
  DECIMATION = round(DT_FISICA * 4 / a.dt)
  DT_FISICA = a.dt
  m.opt.timestep = DT_FISICA
  if a.sin_armadura:
    m.dof_armature[:] = 0.0
  if a.friccion_tanh:
    m.dof_frictionloss[6:] = 0.0
  d = mujoco.MjData(m)

  sess = ort.InferenceSession(a.onnx, providers=["CPUExecutionProvider"])
  meta = sess.get_modelmeta().custom_metadata_map
  nombres = meta["joint_names"].split(",")
  jid = [m.joint(n).id for n in nombres]
  qadr = np.array([m.jnt_qposadr[j] for j in jid])
  vadr = np.array([m.jnt_dofadr[j] for j in jid])
  q_home = np.array([next((v for k, v in HOME.items() if k in n), 0.0) for n in nombres])
  imu_gyro = m.sensor("imu_ang_vel").adr[0]
  torso = m.body("torso").id

  def reiniciar():
    mujoco.mj_resetData(m, d)
    d.qpos[2] = 0.262
    d.qpos[qadr] = q_home
    mujoco.mj_forward(m, d)

  def obs(cmd, accion, paso):
    R = d.xmat[torso].reshape(3, 3)
    g = R.T @ np.array([0.0, 0.0, -1.0])
    fase = (paso * DT_FISICA * DECIMATION) % GAIT_PERIOD / GAIT_PERIOD
    f = np.zeros(2) if np.linalg.norm(cmd) < 0.1 else np.array([np.sin(2 * np.pi * fase), np.cos(2 * np.pi * fase)])
    return np.concatenate([
      d.sensordata[imu_gyro:imu_gyro + 3], g, cmd, f,
      d.qpos[qadr] - q_home, d.qvel[vadr], accion,
    ]).astype(np.float32)[None]

  def correr(cmd, segundos, visor=None):
    cmd = np.asarray(cmd, float)
    accion = np.zeros(12)
    cola = [q_home.copy()] * (a.retardo + 1)
    v_cuerpo, wz, wz_s = [], [], []
    for paso in range(int(segundos / (DT_FISICA * DECIMATION))):
      accion = sess.run(None, {"obs": obs(cmd, accion, paso)})[0][0].astype(float)
      q_obj = q_home + ACTION_SCALE * accion
      for _ in range(DECIMATION):
        cola.append(q_obj)
        objetivo = cola.pop(0)
        d.ctrl[:] = 0
        d.qfrc_applied[:] = 0
        d.qfrc_applied[vadr] = par_servo(objetivo, d.qpos[qadr], d.qvel[vadr])
        if a.friccion_tanh:
          d.qfrc_applied[vadr] -= SERVO["frictionloss"] * np.tanh(d.qvel[vadr] / 0.02)
        mujoco.mj_step(m, d)
        if visor is not None:
          visor.sync()
          time.sleep(DT_FISICA)
      if paso * DT_FISICA * DECIMATION >= 2.0:
        R = d.xmat[torso].reshape(3, 3)
        v_cuerpo.append(R.T @ d.qvel[0:3])
        wz.append(d.qvel[5])
        wz_s.append(d.qvel[5])
      if d.qpos[2] < 0.12:
        return None
    return np.mean(v_cuerpo, axis=0), np.mean(np.abs(wz)), np.mean(wz_s)

  if a.ver:
    reiniciar()
    with mujoco.viewer.launch_passive(m, d) as v:
      correr((-0.25, 0.0, 0.0), 60, visor=v)
    return

  print(f"armadura={'0' if a.sin_armadura else m.dof_armature[6]:}  retardo={a.retardo} pasos")
  for nombre, vx, vy, wz_c in COMANDOS:
    reiniciar()
    r = correr((vx, vy, wz_c), 10.0)
    if r is None:
      print(f"  {nombre}: SE CAYO")
      continue
    v, wz, wz_med = r
    pedido = np.array([vx, vy])
    sigue = (v[:2] @ pedido / (pedido @ pedido) * 100) if pedido.any() else float("nan")
    print(f"  {nombre}: v=({v[0]:+.3f},{v[1]:+.3f})  sigue={sigue:5.1f}%  |wz|={wz:.3f}  wz={wz_med:+.3f}  z={d.qpos[2]:.3f}")


if __name__ == "__main__":
  main()
