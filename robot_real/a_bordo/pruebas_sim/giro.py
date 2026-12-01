"""Uso: giro.py policy.onnx -> giro del torso en sim segun la friccion del pie."""
import sys, json, numpy as np
sys.path.insert(0, "/home/leo/bipedo/repo/robot_real/a_bordo")
import probar_en_mujoco as P
from chaskibot import Controlador, CONFIG, MAPA
from politica import Politica, Articulaciones
cfg = json.loads(CONFIG.read_text()); cfg["imu_calibrada"] = True
pol = Politica(sys.argv[1]); art = Articulaciones(MAPA, pol.nombres)
for mu in (None, 0.6, 0.4, 0.3, 0.2):
  for v in (0.0, 0.12):
    sim = P.Sim(art, pol.home, {"x": "-y", "y": "+x", "z": "+z"})
    pies = [sim.m.geom(n).id for n in ("left_foot_collision", "right_foot_collision")]
    if mu is None: mu0 = sim.m.geom_friction[pies, 0].copy()
    else: sim.m.geom_friction[pies, 0] = mu
    ctrl = Controlador(sim, sim, pol, art, cfg); ctrl.factor = 1.0
    WZ, YAW = [], []
    for k in range(1000):
        ev = {"X"} if k == 0 else ({"R1"} if k == 160 else set())
        ctrl.ciclo(ev, (v / 0.35, 0, 0) if ctrl.estado == "CAMINAR" else (0, 0, 0))
        sim.avanzar(0.02)
        if ctrl.estado == "CAMINAR" and ctrl.paso > 100:
            WZ.append(sim.d.qvel[5]); R = sim.d.xmat[sim.m.body("torso").id].reshape(3, 3); YAW.append(np.arctan2(R[1, 0], R[0, 0]))
    yaw = np.unwrap(YAW)
    print("mu %-5s v=%.2f  %-8s yaw rms %.2f rad/s   giro total %+5.0f grados en %.0f s" % (
        "base" if mu is None else mu, v, ctrl.estado, np.sqrt(np.mean(np.square(WZ))), np.degrees(yaw[-1] - yaw[0]), len(yaw) * 0.02))
print("friccion base del pie:", mu0)
