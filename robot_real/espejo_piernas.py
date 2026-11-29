#!/usr/bin/env python3
"""Replica en espejo la pierna derecha (IDs 1-6) en la izquierda (IDs 7-12).

Mueves la pierna derecha a mano (torque apagado) y la izquierda la copia:
    objetivo_izq = 2048 + SIGNO * (pos_der - 2048)
Con SIGNO = -1 (espejo) es 4096 - pos_der. 2048 = postura erguida calibrada.

Uso:
    python espejo_piernas.py --simular      # solo lee e imprime, NO mueve nada
    python espejo_piernas.py                # mueve la pierna izquierda
Opciones: --puerto COM6  --torque 500  --velocidad 1000  --duracion SEG

Seguridad:
  - Apaga el torque de 1-6 para que la pierna derecha se mueva a mano.
  - No arranca si algun servo esta a mas de START_TOLERANCE pasos de 2048.
  - Antes de activar torque en 7-12 fija el objetivo en su posicion actual.
  - Recorta cada objetivo al rango de mapa_articulaciones.json.
  - Limita torque (registro 48, RAM) y velocidad (41 aceleracion, 46 velocidad).
  - Ctrl+C, error o lecturas fallidas -> apaga torque de 7-12.
"""
import argparse
import json
import time
from pathlib import Path

import leer_servo_st3215 as lector

RIGHT = [1, 2, 3, 4, 5, 6]
LEFT = [7, 8, 9, 10, 11, 12]
# Signo por articulacion (cadera pitch, roll, yaw, rodilla, tobillo roll, pitch).
# -1 = espejo (invertido). Cambia a +1 la que se mueva al reves.
SIGNOS = [-1, -1, -1, -1, -1, -1]

BAUD = 1_000_000
INST_WRITE = 0x03
INST_SYNC_WRITE = 0x83
ADDR_TORQUE_ENABLE = 40
ADDR_ACCELERATION = 41
ADDR_GOAL_POSITION = 42
ADDR_TORQUE_LIMIT = 48
ADDR_POSITION = 56
CENTER = 2048
START_TOLERANCE = 250  # ~22 grados
MAX_FAILED_CYCLES = 5
MAP_FILE = Path(__file__).with_name("mapa_articulaciones.json")


def write(port, servo_id, address, data):
    body = bytes((servo_id, len(data) + 3, INST_WRITE, address)) + bytes(data)
    packet = b"\xff\xff" + body + bytes((lector.checksum(body),))
    port.reset_input_buffer()
    port.write(packet)
    port.flush()
    try:
        lector.read_status(port, servo_id, packet, lector.READ_TIMEOUT_S)
    except lector.ChecksumError:
        pass


def sync_write(port, address, per_servo):
    """per_servo: {id: bytes}, todos de la misma longitud. Sin respuesta."""
    size = len(next(iter(per_servo.values())))
    params = bytes((address, size))
    for servo_id, data in per_servo.items():
        params += bytes((servo_id,)) + bytes(data)
    body = bytes((0xFE, len(params) + 2, INST_SYNC_WRITE)) + params
    port.write(b"\xff\xff" + body + bytes((lector.checksum(body),)))
    port.flush()


def u16(value):
    return int(value).to_bytes(2, "little")


def read_position(port, servo_id):
    return int.from_bytes(lector.read_registers(port, servo_id, ADDR_POSITION, 2)[0], "little")


def load_limits():
    servos = json.loads(MAP_FILE.read_text(encoding="utf-8"))["servos"]
    limits = {}
    for servo_id in LEFT:
        if "tope_pasos" in servos[str(servo_id)]:  # Topes medidos en el robot
            limits[servo_id] = tuple(servos[str(servo_id)]["tope_pasos"])
            continue
        lo, hi = servos[str(servo_id)]["rango_modelo_pasos_aprox"]
        # El signo real aun no se ha medido: rango simetrico con el mayor margen.
        span = max(CENTER - lo, hi - CENTER)
        limits[servo_id] = (CENTER - span, CENTER + span)
    return limits


def mirror(right_pos, sign, limits):
    lo, hi = limits
    return max(lo, min(hi, CENTER + sign * (right_pos - CENTER)))


def disable_left(port):
    for servo_id in LEFT:
        try:
            write(port, servo_id, ADDR_TORQUE_ENABLE, [0])
        except Exception:  # Seguir intentando con los demas
            pass
    print("Torque de la pierna izquierda (7-12) APAGADO.")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--puerto", default="COM6")
    ap.add_argument("--simular", action="store_true")
    ap.add_argument("--torque", type=int, default=500, help="limite 0-1000 (por defecto 500 = 50%%)")
    ap.add_argument("--velocidad", type=int, default=1000)
    ap.add_argument("--aceleracion", type=int, default=30)
    ap.add_argument("--duracion", type=float, default=0, help="segundos; 0 = hasta Ctrl+C")
    ap.add_argument("--registrar", metavar="JSON", help="lee tambien la pierna izquierda y guarda min/max")
    args = ap.parse_args()
    limits = load_limits()

    with lector.open_port(args.puerto, BAUD) as port:
        pos = {i: read_position(port, i) for i in RIGHT + LEFT}
        print("Posiciones iniciales:", pos)
        far = {i: p for i, p in pos.items() if abs(p - CENTER) > START_TOLERANCE}
        if far:
            print(f"NO ARRANCO: estos servos estan a mas de {START_TOLERANCE} pasos de la postura erguida: {far}")
            print("Pon las dos piernas rectas y vuelve a intentarlo.")
            return 1

        if not args.simular:
            for i in RIGHT:
                write(port, i, ADDR_TORQUE_ENABLE, [0])
            for i in LEFT:
                write(port, i, ADDR_TORQUE_LIMIT, u16(args.torque))
                write(port, i, ADDR_ACCELERATION, [args.aceleracion])
                # Objetivo = posicion actual, tiempo 0, velocidad limitada
                write(port, i, ADDR_GOAL_POSITION, u16(pos[i]) + u16(0) + u16(args.velocidad))
            for i in LEFT:
                write(port, i, ADDR_TORQUE_ENABLE, [1])
            print(f"Pierna izquierda ACTIVA (torque {args.torque}/1000, velocidad {args.velocidad}). Ctrl+C para parar.")
        else:
            print("MODO SIMULACION: no se escribe nada en los servos.")

        start = time.monotonic()
        extremes, max_lag = {}, {}
        failed = 0
        last_print = 0
        try:
            while not args.duracion or time.monotonic() - start < args.duracion:
                try:
                    right = [read_position(port, i) for i in RIGHT]
                    left = [read_position(port, i) for i in LEFT] if args.registrar else None
                    failed = 0
                except RuntimeError as exc:
                    failed += 1
                    if failed >= MAX_FAILED_CYCLES:
                        print(f"Demasiadas lecturas fallidas ({exc}). Paro.")
                        break
                    continue
                targets = {l: mirror(r, s, limits[l]) for l, r, s in zip(LEFT, right, SIGNOS)}
                if args.registrar:
                    for servo_id, p in zip(RIGHT + LEFT, right + left):
                        lo, hi = extremes.get(servo_id, (p, p))
                        extremes[servo_id] = (min(lo, p), max(hi, p))
                    for l, t, p in zip(LEFT, targets.values(), left):
                        max_lag[l] = max(max_lag.get(l, 0), abs(t - p))
                if not args.simular:
                    sync_write(port, ADDR_GOAL_POSITION,
                               {l: u16(t) + u16(0) + u16(args.velocidad) for l, t in targets.items()})
                now = time.monotonic()
                if now - last_print > 0.5:
                    last_print = now
                    line = ("der " + " ".join(f"{p:4}" for p in right)
                            + "  ->  obj " + " ".join(f"{t:4}" for t in targets.values()))
                    if left:
                        line += "  real " + " ".join(f"{p:4}" for p in left)
                    print(line, flush=True)
                time.sleep(0.02)
        except KeyboardInterrupt:
            print("\nCtrl+C")
        finally:
            if not args.simular:
                disable_left(port)
            if args.registrar and extremes:
                Path(args.registrar).write_text(json.dumps(
                    {"extremos": {str(k): v for k, v in sorted(extremes.items())},
                     "max_diferencia_objetivo_real_izq": {str(k): v for k, v in sorted(max_lag.items())}},
                    indent=1), encoding="utf-8")
                print(f"Extremos guardados en {args.registrar}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
