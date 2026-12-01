"""Uso: giro2.py policy.onnx -> giro del torso en sim con retraso de servos y signo del gyro z."""
import sys, json, numpy as np, mujoco
sys.path.insert(0, "/home/leo/bipedo/repo/robot_real/a_bordo")
import probar_en_mujoco as P
from chaskibot import Controlador, CONFIG, MAPA
from politica import Politica, Articulaciones
cfg = json.loads(CONFIG.read_text()); cfg["imu_calibrada"] = True
pol = Politica(sys.argv[1]); art = Articulaciones(MAPA, pol.nombres)

class Sim2(P.Sim):
    def __init__(self, *a, retraso_ms=5, signo_gz=1.0, **k):
        super().__init__(*a, **k)
        self.cola = [self.obj.copy()] * max(1, round(retraso_ms / (P.DT * 1000)))
        self.sgz = signo_gz
    def avanzar(self, segundos):
        for _ in range(round(segundos / P.DT)):
            self.cola.append(self.obj.copy()); objetivo = self.cola.pop(0)
            self.d.qfrc_applied[:] = 0
            if self.torque_on:
                self.d.qfrc_applied[self.va] = P.par_servo(objetivo, self.d.qpos[self.qa], self.d.qvel[self.va])
            mujoco.mj_step(self.m, self.d)
            g_m = self.M_lee @ (self.M_chip.T @ self.d.sensordata[self.gyro:self.gyro + 3])
            a_m = self.M_lee @ (self.M_chip.T @ self.d.sensordata[self.acc:self.acc + 3])
            g_m[2] *= self.sgz
            self.filtro.actualizar(g_m, a_m, P.DT)
            self._gyro_modelo = g_m

if __name__ != "__main__": casos = []
else: casos = [("normal (5 ms)", 5, 1), ("retraso 20 ms", 20, 1), ("retraso 40 ms", 40, 1), ("retraso 60 ms", 60, 1),
         ("gyro z invertido", 5, -1)]
for nombre, ret, s in casos:
  for v in (0.0, 0.12):
    sim = Sim2(art, pol.home, {"x": "-y", "y": "+x", "z": "+z"}, retraso_ms=ret, signo_gz=s)
    ctrl = Controlador(sim, sim, pol, art, cfg); ctrl.factor = 1.0
    WZ, YAW, INC = [], [], []
    for k in range(1000):
        ev = {"X"} if k == 0 else ({"R1"} if k == 160 else set())
        ctrl.ciclo(ev, (v / 0.35, 0, 0) if ctrl.estado == "CAMINAR" else (0, 0, 0))
        if k == 300: sim.d.qvel[5] += 0.5   # empujon de giro para ver si lo frena o lo amplifica
        sim.avanzar(0.02)
        if ctrl.estado == "CAMINAR" and ctrl.paso > 100:
            WZ.append(sim.d.qvel[5]); R = sim.d.xmat[sim.m.body("torso").id].reshape(3, 3)
            YAW.append(np.arctan2(R[1, 0], R[0, 0])); INC.append(np.degrees(np.arccos(np.clip(R[2, 2], -1, 1))))
    yaw = np.unwrap(YAW) if YAW else np.zeros(1)
    print("%-17s v=%.2f  %-8s yaw rms %.2f rad/s  giro total %+5.0f grados  incl max %4.1f" % (
        nombre, v, ctrl.estado, np.sqrt(np.mean(np.square(WZ))) if WZ else 0, np.degrees(yaw[-1] - yaw[0]), max(INC) if INC else 0))
