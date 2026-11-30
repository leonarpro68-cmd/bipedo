"""Prueba el programa a bordo contra MuJoCo, en el PC (env conda unitree_rl_mjlab).

Usa el MISMO Controlador de chaskibot.py, pero el bus y la IMU son de mentira:
  - el bus devuelve pasos enteros con los signos de mapa_articulaciones.json y recorta
    los objetivos a los topes, como los servos reales;
  - la IMU entrega giroscopio y acelerometro en un marco de sensor girado (--ejes) y el
    filtro de gravedad los procesa a 200 Hz, como en la Pi.
Si aqui camina igual que en medir_politica.py, las conversiones del programa estan bien.

Uso:  python probar_en_mujoco.py [policy.onnx] [--ejes '{"x":"-y","y":"+x","z":"+z"}'] [--ver]
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

AQUI = Path(__file__).resolve().parent
sys.path.insert(0, str(AQUI))

from chaskibot import CONFIG, MAPA, POLITICA, Controlador  # noqa: E402
from imu_bmi088 import FiltroGravedad, matriz_ejes, matriz_montaje  # noqa: E402
from politica import CENTRO, PASO_RAD, Articulaciones, Politica  # noqa: E402

XMLS = Path.home() / "unitree_rl_mjlab/src/assets/robots/bipedo/xmls"
SERVO = json.loads((XMLS / "servo_sts3215_12v.json").read_text())["mujoco"]
DT = 0.005


def par_servo(q_obj, q, qd):
    """PD + recta par-velocidad, igual que el DcMotorActuator de mjlab."""
    kp, kd, sat, vmax, lim = SERVO["kp"], SERVO["kd"], SERVO["saturation_effort"], SERVO["velocity_limit"], SERVO["effort_limit"]
    tau = kp * (q_obj - q) - kd * qd
    v = np.clip(qd, -vmax * (1 + lim / sat), vmax * (1 + lim / sat))
    return np.clip(tau, np.maximum(sat * (-1 - v / vmax), -lim), np.minimum(sat * (1 - v / vmax), lim))


class Estado:
    def __init__(self, pos, vel):
        self.pos, self.vel, self.carga, self.voltaje, self.temp, self.error = pos, vel, 0, 12.1, 30, 0


class Sim:
    def __init__(self, art: Articulaciones, home, ejes, montaje=None, corregir=False):
        self.m = mujoco.MjModel.from_xml_path(str(XMLS / "scene_bipedo.xml"))
        self.m.opt.timestep = DT
        self.d = mujoco.MjData(self.m)
        self.art = art
        jid = [self.m.joint(n).id for n in art.nombres]
        self.qa = np.array([self.m.jnt_qposadr[j] for j in jid])
        self.va = np.array([self.m.jnt_dofadr[j] for j in jid])
        self.gyro = self.m.sensor("imu_ang_vel").adr[0]
        self.acc = self.m.sensor("imu_lin_acc").adr[0]
        self.M = matriz_ejes(ejes)
        # Chip torcido: lee como si el torso estuviera inclinado (g_nivelado = montaje).
        R = matriz_montaje(montaje) if montaje is not None else np.eye(3)
        self.M_chip = R @ self.M  # v_sensor = M_chip^T @ v_modelo
        self.M_lee = self.M_chip if corregir else self.M  # lo que usa el programa a bordo
        self.filtro = FiltroGravedad()
        self.torque_on = False
        self.obj = home.copy()
        self.cola = [home.copy()]
        mujoco.mj_resetData(self.m, self.d)
        self.d.qpos[2] = 0.262
        self.d.qpos[self.qa] = home
        mujoco.mj_forward(self.m, self.d)

    # ---- interfaz de bus
    def leer_estados(self, ids):
        pasos = np.rint(CENTRO + self.art.signo * self.d.qpos[self.qa] / PASO_RAD).astype(int)
        vel = np.rint(self.art.signo * self.d.qvel[self.va] / PASO_RAD).astype(int)
        return {i: Estado(int(p), int(v)) for i, p, v in zip(self.art.ids, pasos, vel)}

    def objetivos(self, pasos, velocidad=0):
        p = np.array([pasos[i] for i in self.art.ids])
        self.obj = self.art.a_rad(p)

    def torque(self, ids, on):
        self.torque_on = on

    def aceleracion(self, ids, v):
        pass

    # ---- interfaz de IMU
    def estado(self):
        return self._gyro_modelo.copy(), self.filtro.g.copy(), np.zeros(3), 0.0

    def avanzar(self, segundos):
        for _ in range(round(segundos / DT)):
            self.cola.append(self.obj.copy())
            objetivo = self.cola.pop(0)  # 5 ms de retardo del bus
            self.d.qfrc_applied[:] = 0
            if self.torque_on:
                self.d.qfrc_applied[self.va] = par_servo(objetivo, self.d.qpos[self.qa], self.d.qvel[self.va])
            mujoco.mj_step(self.m, self.d)
            # El sensor esta girado: lo que mide es M^T (vector del modelo); la IMU lo deshace con M
            g_s = self.M_chip.T @ self.d.sensordata[self.gyro:self.gyro + 3]
            a_s = self.M_chip.T @ self.d.sensordata[self.acc:self.acc + 3]
            g_m, a_m = self.M_lee @ g_s, self.M_lee @ a_s
            self.filtro.actualizar(g_m, a_m, DT)
            self._gyro_modelo = g_m

    _gyro_modelo = np.zeros(3)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("onnx", nargs="?", default=str(POLITICA))
    ap.add_argument("--ejes", default='{"x": "-y", "y": "+x", "z": "+z"}', help="orientacion de prueba del sensor")
    ap.add_argument("--ver", action="store_true")
    ap.add_argument("--montaje", help="gravedad con el torso nivelado, p. ej. '-0.0021,-0.02,-0.9998': simula el chip torcido")
    ap.add_argument("--corregir", action="store_true", help="aplicar la correccion de montaje (como imu_gravedad_nivelada)")
    a = ap.parse_args()
    cfg = json.loads(CONFIG.read_text())
    cfg["imu_calibrada"] = True
    pol = Politica(a.onnx)
    art = Articulaciones(MAPA, pol.nombres)
    print(f"politica {a.onnx}\nejes de prueba {a.ejes}")

    pruebas = [("adelante 0.35", (1.0, 0, 0)), ("adelante 0.20", (0.2 / 0.35, 0, 0)), ("atras    0.20", (-1.0, 0, 0)),
               ("lateral  0.15", (0, 1.0, 0)), ("giro     0.80", (0, 0, 1.0)), ("quieto", (0, 0, 0))]
    if a.ver:
        pruebas = [("adelante 0.25", (0.25 / 0.35, 0, 0))]
    for nombre, palancas in pruebas:
        mont = [float(x) for x in a.montaje.split(",")] if a.montaje else None
        sim = Sim(art, pol.home, json.loads(a.ejes), mont, a.corregir)
        ctrl = Controlador(sim, sim, pol, art, cfg)
        ctrl.factor = 1.0
        visor = mujoco.viewer.launch_passive(sim.m, sim.d) if a.ver else None
        v, wz, t = [], [], 0.0
        eventos = {0.0: "X", 3.2: "R1"}
        caida = None
        n = 900 if a.ver else 660  # 10 s (2 de arranque + 8 de medida)
        for k in range(n + 50):
            ev = {e for tt, e in eventos.items() if abs(t - tt) < 0.01}
            ctrl.ciclo(ev, palancas if ctrl.estado == "CAMINAR" else (0, 0, 0))
            sim.avanzar(0.02)
            t += 0.02
            if visor:
                visor.sync()
                time.sleep(0.02)
            if ctrl.estado == "APAGADO" and k > 1:
                caida = ctrl.motivo
                break
            if ctrl.estado == "CAMINAR" and ctrl.paso > 100:
                R = sim.d.xmat[sim.m.body("torso").id].reshape(3, 3)
                v.append(R.T @ sim.d.qvel[0:3])
                wz.append(sim.d.qvel[5])
        if caida:
            print(f"  {nombre}: PARADA ({caida})")
            continue
        v = np.mean(v, axis=0)
        pedido = ctrl.cmd
        ref = pedido[:2] @ pedido[:2]
        sigue = (v[:2] @ pedido[:2] / ref * 100) if ref > 0 else (np.mean(wz) / pedido[2] * 100 if pedido[2] else float("nan"))
        g_real = sim.d.xmat[sim.m.body("torso").id].reshape(3, 3).T @ [0, 0, -1]
        print(f"  {nombre}: v=({v[0]:+.3f},{v[1]:+.3f}) wz={np.mean(wz):+.3f}  sigue={sigue:5.1f}%  |wz|={np.mean(np.abs(wz)):.3f}"
              f"  error gravedad={np.degrees(np.arccos(np.clip(g_real @ sim.filtro.g, -1, 1))):.2f} grados")


if __name__ == "__main__":
    if "--ver" in sys.argv:
        import mujoco.viewer  # noqa: F401
    main()
