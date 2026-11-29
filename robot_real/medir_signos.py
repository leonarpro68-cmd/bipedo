#!/usr/bin/env python3
"""Mide el signo de cada servo respecto al modelo MuJoCo y corrige mapa_articulaciones.json.

Uso:  python medir_signos.py [COMx] [ID ...]   (por defecto COM6 y los 12 IDs)
      Con IDs solo mide esos; los demas conservan el signo ya guardado.

SOLO LEE los servos (no activa torque ni escribe registros). Con el torque
apagado, el script te pide mover A MANO cada articulacion en el sentido
POSITIVO del modelo; detecta hacia donde cambian los pasos y anota:
    signo = +1  si los pasos SUBEN al moverla en el sentido positivo del modelo
    signo = -1  si BAJAN
Despues vuelve la articulacion a su sitio y pasa a la siguiente.

Modelo de referencia: bipedo.xml del repositorio (el de la politica entrenada).
En el modelo el frente es -x, asi que las articulaciones left_* estan en +y,
que es el lado DERECHO del robot:
    IDs 1-6  (pierna DERECHA)   -> left_*_joint
    IDs 7-12 (pierna IZQUIERDA) -> right_*_joint
"""
import json
import math
import sys
import time
from datetime import datetime
from pathlib import Path

import leer_servo_st3215 as lector

BAUD = 1_000_000
ADDR_TORQUE_ENABLE = 40
ADDR_POSITION = 56
MOVE_STEPS = 150      # cuanto hay que mover para dar el signo por medido (~13 grados)
RETURN_STEPS = 80     # cerca de la posicion inicial = ya la devolviste
STEPS_PER_RAD = 4096 / (2 * math.pi)
MAP_FILE = Path(__file__).with_name("mapa_articulaciones.json")

CHAIN = ["hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_roll", "ankle_pitch"]
NAMES_ES = {"hip_pitch": "cadera pitch", "hip_roll": "cadera roll", "hip_yaw": "cadera yaw",
            "knee": "rodilla", "ankle_roll": "tobillo roll", "ankle_pitch": "tobillo pitch"}
# Sentido POSITIVO del modelo (ejes del bipedo.xml del repo; frente -x, +y = derecha del robot)
POSITIVE = {
    "hip_pitch": "lleva el MUSLO HACIA ADELANTE",
    "hip_roll": "desplaza el PIE hacia la IZQUIERDA del robot",
    "hip_yaw": "gira la PUNTA del pie hacia la IZQUIERDA del robot",
    "knee": "DOBLA la rodilla (talon hacia atras)",
    "ankle_roll": "BAJA el BORDE DERECHO del pie (lado derecho del robot)",
    "ankle_pitch": "BAJA la PUNTA del pie",
}
# Rangos del bipedo.xml del repo (rad)
RANGES = {
    "left_hip_pitch_joint": (-1.3090, 0.8727), "right_hip_pitch_joint": (-1.3090, 0.8727),
    "left_hip_roll_joint": (-0.4887, 0.6632), "right_hip_roll_joint": (-0.6632, 0.4887),
    "left_hip_yaw_joint": (-0.6632, 0.6632), "right_hip_yaw_joint": (-0.6632, 0.6632),
    "left_knee_joint": (-0.0873, 1.7453), "right_knee_joint": (-0.0873, 1.7453),
    "left_ankle_roll_joint": (-0.5236, 0.5236), "right_ankle_roll_joint": (-0.5236, 0.5236),
    "left_ankle_pitch_joint": (-0.9599, 0.9599), "right_ankle_pitch_joint": (-0.9599, 0.9599),
}
HOME = {"hip_pitch": 0.30, "knee": 0.60, "ankle_pitch": -0.30}  # pose inicial de la politica


def model_joint(servo_id):
    side = "left" if servo_id <= 6 else "right"
    return f"{side}_{CHAIN[(servo_id - 1) % 6]}_joint"


def read_pos(port, servo_id):
    return int.from_bytes(lector.read_registers(port, servo_id, ADDR_POSITION, 2)[0], "little")


def measure(port, servo_id):
    joint = CHAIN[(servo_id - 1) % 6]
    leg = "DERECHA" if servo_id <= 6 else "IZQUIERDA"
    base = read_pos(port, servo_id)
    print(f"\n[ID {servo_id:2}] pierna {leg}, {NAMES_ES[joint]}  ({model_joint(servo_id)})")
    print(f"   Mueve a mano: {POSITIVE[joint]}.  (posicion inicial {base})")
    while True:
        delta = read_pos(port, servo_id) - base
        if abs(delta) >= MOVE_STEPS:
            break
        time.sleep(0.03)
    sign = 1 if delta > 0 else -1
    print(f"   Pasos {'SUBEN' if sign > 0 else 'BAJAN'} -> signo {sign:+d}.  Devuelvela a su sitio...")
    t0 = time.monotonic()
    while abs(read_pos(port, servo_id) - base) > RETURN_STEPS and time.monotonic() - t0 < 30:
        time.sleep(0.03)
    return sign


def to_steps(sign, rad):
    return round(2048 + sign * rad * STEPS_PER_RAD)


def main():
    args = sys.argv[1:]
    port_name = args.pop(0) if args and args[0].upper().startswith("COM") else "COM6"
    ids = [int(a) for a in args] or list(range(1, 13))
    signs = {}
    with lector.open_port(port_name, BAUD) as port:
        on = [i for i in range(1, 13)
              if lector.read_registers(port, i, ADDR_TORQUE_ENABLE, 1)[0][0]]
        if on:
            raise SystemExit(f"FALLO: torque activado en {on}. Apagalo (p. ej. boton O en mando_ps5.py).")
        print("Torque apagado en los 12. Mueve cada articulacion SOLO en el sentido indicado,")
        print("unos 15-20 grados, y devuelvela. Ctrl+C para abortar sin guardar nada.")
        print("Colocate DETRAS del robot: asi su izquierda y su derecha son las tuyas.")
        for servo_id in ids:
            signs[servo_id] = measure(port, servo_id)

    data = json.loads(MAP_FILE.read_text(encoding="utf-8"))
    for servo_id in range(1, 13):
        if servo_id not in signs:
            old = data["servos"][str(servo_id)].get("signo")
            if old not in (1, -1):
                raise SystemExit(f"FALLO: el ID {servo_id} no tiene signo guardado; midelo tambien.")
            signs[servo_id] = old
    signs = dict(sorted(signs.items()))
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    MAP_FILE.with_name(f"mapa_articulaciones_antes_signos_{stamp}.json").write_text(
        json.dumps(data, indent=1, ensure_ascii=False), encoding="utf-8")
    print("\nID  articulacion modelo        signo  rango modelo (pasos)  topes      pose inicial")
    for servo_id, sign in signs.items():
        s = data["servos"][str(servo_id)]
        joint = model_joint(servo_id)
        lo, hi = RANGES[joint]
        steps = sorted((to_steps(sign, lo), to_steps(sign, hi)))
        home = to_steps(sign, HOME.get(CHAIN[(servo_id - 1) % 6], 0.0))
        s["articulacion"] = joint
        s["signo"] = sign
        s["rango_modelo_rad"] = [lo, hi]
        s["rango_modelo_pasos_aprox"] = steps
        s["pose_inicial_politica_pasos"] = home
        tope = s.get("tope_pasos", ["?", "?"])
        print(f"{servo_id:2}  {joint:26} {sign:+d}     {steps[0]:4}-{steps[1]:4}            "
              f"{tope[0]}-{tope[1]}  {home}")
    data["descripcion"] = ("Mapa ID de servo -> articulacion del modelo MuJoCo (bipedo.xml del repo). "
                           "IDs 1-6 pierna DERECHA = left_* del modelo; 7-12 IZQUIERDA = right_*.")
    data["fuente_nombres_y_rangos"] = "GitHub leonarpro68-cmd/bipedo: mjlab/src/assets/robots/bipedo/xmls/bipedo.xml"
    data["notas"].append(f"{stamp}: nombres corregidos (frente del modelo = -x, left_* = pierna derecha) "
                         "y signos medidos a mano con medir_signos.py. "
                         "rad_modelo = signo * (pasos - 2048) * 2*pi/4096.")
    MAP_FILE.write_text(json.dumps(data, indent=1, ensure_ascii=False), encoding="utf-8")
    print(f"\nGuardado en {MAP_FILE.name} (copia previa: mapa_articulaciones_antes_signos_{stamp}.json)")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        print("\nAbortado: no se guardo nada.")
        sys.exit(1)
