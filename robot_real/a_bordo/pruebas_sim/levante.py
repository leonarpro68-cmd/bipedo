"""Uso: levante.py policy.onnx  -> levante del pie en sim a varias velocidades (mismo controlador de la Pi)."""
import sys, json, numpy as np
sys.path.insert(0, "/home/leo/bipedo/repo/robot_real/a_bordo")
import probar_en_mujoco as P
from chaskibot import Controlador, CONFIG, MAPA
from politica import Politica, Articulaciones
cfg = json.loads(CONFIG.read_text()); cfg["imu_calibrada"] = True
pol = Politica(sys.argv[1]); art = Articulaciones(MAPA, pol.nombres)
for v in (0.12, 0.2, 0.35):
    sim = P.Sim(art, pol.home, {"x": "-y", "y": "+x", "z": "+z"})
    ctrl = Controlador(sim, sim, pol, art, cfg); ctrl.factor = 1.0
    sids = [sim.m.site(n).id for n in ("left_foot", "right_foot")]
    Z, V, WZ = [], [], []
    for k in range(760):
        ev = {"X"} if k == 0 else ({"R1"} if k == 160 else set())
        ctrl.ciclo(ev, (v / 0.35, 0, 0) if ctrl.estado == "CAMINAR" else (0, 0, 0))
        sim.avanzar(0.02)
        if ctrl.estado == "CAMINAR" and ctrl.paso > 150:
            Z.append(sim.d.site_xpos[sids, 2].copy())
            R = sim.d.xmat[sim.m.body("torso").id].reshape(3, 3); V.append((R.T @ sim.d.qvel[0:3])[0]); WZ.append(sim.d.qvel[5])
    Z = np.array(Z); z0 = np.percentile(Z, 2, axis=0)
    print("v=%.2f  estado %-8s levante p95 izq/der %4.1f / %4.1f mm  (max %4.1f)  sigue %5.1f%%  yaw rms %.2f" % (
        v, ctrl.estado, *((np.percentile(Z, 95, axis=0) - z0) * 1000), (Z.max() - z0.min()) * 1000, -np.mean(V) / v * 100, np.sqrt(np.mean(np.square(WZ)))))
