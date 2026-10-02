"""Genera las imagenes de docs/img: diseno, simulacion en MuJoCo y pruebas de la pierna real.

Uso (env conda unitree_rl_mjlab, desde la raiz del repo):
  MUJOCO_GL=egl python docs/generar_capturas.py
La captura de Gazebo (docs/img/gazebo.png) se saca aparte, con la GUI abierta.
"""

from __future__ import annotations

import csv
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import imageio_ffmpeg  # noqa: E402
import mediapy  # noqa: E402

mediapy.set_ffmpeg(imageio_ffmpeg.get_ffmpeg_exe())  # sin ffmpeg de apt
import mujoco  # noqa: E402
import numpy as np  # noqa: E402
import onnxruntime as ort  # noqa: E402

RAIZ = Path(__file__).resolve().parents[1]
IMG = RAIZ / "docs" / "img"
XMLS = RAIZ / "mjlab/src/assets/robots/bipedo/xmls"
sys.path.insert(0, str(RAIZ / "gazebo"))
import referencia_mujoco as ref  # noqa: E402

ARTICULACIONES = ["hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_roll", "ankle_pitch"]


def modelo():
  m = mujoco.MjModel.from_xml_path(str(XMLS / "scene_bipedo.xml"))
  m.vis.global_.offwidth, m.vis.global_.offheight = 1600, 1200
  return m, mujoco.MjData(m)


def pose_home(m, d, nombres):
  mujoco.mj_resetData(m, d)
  d.qpos[2] = 0.262
  for n in nombres:
    d.qpos[m.jnt_qposadr[m.joint(n).id]] = next((v for k, v in ref.HOME.items() if k in n), 0.0)
  mujoco.mj_forward(m, d)


def camara(az, el, dist=0.75, mirar=(0, 0, 0.17)):
  c = mujoco.MjvCamera()
  c.lookat[:] = mirar
  c.azimuth, c.elevation, c.distance = az, el, dist
  return c


def diseno():
  m, d = modelo()
  nombres = [m.joint(j).name for j in range(1, m.njnt)]
  pose_home(m, d, nombres)
  r = mujoco.Renderer(m, 600, 480)
  vistas = [("frente", 180, -8), ("lado", 90, -8), ("isometrica", 215, -22), ("atras", 0, -8)]
  imgs = []
  for _, az, el in vistas:
    r.update_scene(d, camara(az, el))
    imgs.append(r.render())
  # Colisiones (cajas que usa la fisica) en vez de las mallas.
  opt = mujoco.MjvOption()
  opt.geomgroup[:] = [1, 1, 0, 1, 0, 0]
  r.update_scene(d, camara(215, -22), opt)
  col = r.render()
  r.close()
  mediapy.write_image(IMG / "diseno_vistas.png", np.concatenate(imgs, axis=1))
  mediapy.write_image(IMG / "diseno_colisiones.png", np.concatenate([imgs[2], col], axis=1))
  print("diseno_vistas.png, diseno_colisiones.png")


def marcha():
  """La politica caminando hacia adelante (-x del modelo) en MuJoCo puro."""
  m, d = modelo()
  sess = ort.InferenceSession(str(RAIZ / "politica/policy.onnx"), providers=["CPUExecutionProvider"])
  nombres = sess.get_modelmeta().custom_metadata_map["joint_names"].split(",")
  qadr = np.array([m.jnt_qposadr[m.joint(n).id] for n in nombres])
  vadr = np.array([m.jnt_dofadr[m.joint(n).id] for n in nombres])
  q_home = np.array([next((v for k, v in ref.HOME.items() if k in n), 0.0) for n in nombres])
  gyro = m.sensor("imu_ang_vel").adr[0]
  torso = m.body("torso").id
  pose_home(m, d, nombres)

  r = mujoco.Renderer(m, 360, 480)
  cam = mujoco.MjvCamera()
  cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
  cam.trackbodyid = torso
  cam.distance, cam.azimuth, cam.elevation = 0.9, 230, -15

  cmd = np.array([-0.30, 0.0, 0.0])
  accion = np.zeros(12)
  cola = [q_home.copy()] * 2
  cuadros = []
  for paso in range(int(6.0 / 0.02)):
    R = d.xmat[torso].reshape(3, 3)
    fase = (paso * 0.02) % ref.GAIT_PERIOD / ref.GAIT_PERIOD
    obs = np.concatenate([d.sensordata[gyro:gyro + 3], R.T @ [0, 0, -1.0], cmd,
                          [np.sin(2 * np.pi * fase), np.cos(2 * np.pi * fase)],
                          d.qpos[qadr] - q_home, d.qvel[vadr], accion]).astype(np.float32)[None]
    accion = sess.run(None, {"obs": obs})[0][0].astype(float)
    for _ in range(4):
      cola.append(q_home + ref.ACTION_SCALE * accion)
      d.qfrc_applied[vadr] = ref.par_servo(cola.pop(0), d.qpos[qadr], d.qvel[vadr])
      mujoco.mj_step(m, d)
    if paso >= 50 and paso % 2 == 0:  # tras 1 s de arranque, a 25 fps
      r.update_scene(d, cam)
      cuadros.append(r.render())
  r.close()
  mediapy.write_video(IMG / "mujoco_caminando.gif", cuadros, fps=25, codec="gif")
  sel = [cuadros[i] for i in np.linspace(0, 24, 6).astype(int)]  # un ciclo de marcha (0.5 s = 12 cuadros)
  mediapy.write_image(IMG / "mujoco_secuencia.png", np.concatenate(sel, axis=1))
  print(f"mujoco_caminando.gif ({len(cuadros)} cuadros), mujoco_secuencia.png")


def pierna():
  """Carga de cada servo de la pierna derecha real en las pruebas con el mando."""
  archivos = sorted((RAIZ / "pierna_derecha/registros").glob("*.csv"))
  datos = []
  for f in archivos:
    with open(f) as fh:
      filas = list(csv.DictReader(fh))
    if len(filas) > 100:
      datos.append((f.stem.removeprefix("pierna_"), filas))
  fig, ejes = plt.subplots(len(datos), 1, figsize=(11, 2.6 * len(datos)), sharey=True, squeeze=False)
  resumen = []
  for ax, (nombre, filas) in zip(ejes[:, 0], datos):
    t = np.array([float(x["t"]) for x in filas])
    for n in ARTICULACIONES:
      c = np.array([abs(float(x[f"{n}_carga_pct"])) if x[f"{n}_carga_pct"] else np.nan for x in filas])
      ax.plot(t, c, lw=1, label=n)
      resumen.append((nombre, n, np.nanmax(c), np.nanpercentile(c, 95)))
    ax.axhline(100, color="k", ls="--", lw=0.8)
    ax.set_title(f"Prueba {nombre}", fontsize=10, loc="left")
    ax.set_ylabel("carga [% par bloqueo]")
    ax.set_ylim(0, 105)
    ax.grid(alpha=0.3)
  ejes[0, 0].legend(ncol=6, fontsize=8, loc="upper right")
  ejes[-1, 0].set_xlabel("tiempo [s]")
  fig.suptitle("Pierna derecha real, STS3215 7.4 V (100 % = 1.91 N m). Movida con el mando PS5", fontsize=11)
  fig.tight_layout()
  fig.savefig(IMG / "pierna_carga.png", dpi=110)
  print("pierna_carga.png")
  for nombre, n, mx, p95 in resumen:
    print(f"  {nombre} {n:12s} max {mx:5.1f}%  p95 {p95:5.1f}%")


if __name__ == "__main__":
  IMG.mkdir(parents=True, exist_ok=True)
  diseno()
  marcha()
  pierna()
