#!/usr/bin/env python3
"""Escribe los topes de giro (limites de angulo) en los 12 servos.

Uso:  python poner_topes_st3215.py extremos_piernas.json [--puerto COM6] [--margen 20] [--simular]

Toma los extremos medidos en la pierna derecha (IDs 1-6), los recorta MARGEN
pasos hacia dentro y los replica en espejo en la izquierda (IDs 7-12):
    izq = [4096 - max_der, 4096 - min_der]
Escribe min (dir. 9-10) y max (dir. 11-12) con la EEPROM desbloqueada y luego
bloqueada. No activa torque ni mueve nada. Guarda copia previa en backups_servos/
y anota los topes en mapa_articulaciones.json.
"""
import argparse
import json
import time
from datetime import datetime
from pathlib import Path

import leer_servo_st3215 as lector
from cambiar_id_st3215 import BACKUP_DIR, write_register

BAUD = 1_000_000
ADDR_MIN_ANGLE = 9
ADDR_MAX_ANGLE = 11
ADDR_LOCK = 55
MAP_FILE = Path(__file__).with_name("mapa_articulaciones.json")


def compute_limits(extremes, margin):
    limits = {}
    for right_id in range(1, 7):
        lo, hi = extremes[str(right_id)]
        lo, hi = lo + margin, hi - margin
        limits[right_id] = (lo, hi)
        limits[right_id + 6] = (4096 - hi, 4096 - lo)
    return limits


def write_u16(port, servo_id, address, value):
    write_register(port, servo_id, address, value & 0xFF)
    write_register(port, servo_id, address + 1, value >> 8)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("extremos")
    ap.add_argument("--puerto", default="COM6")
    ap.add_argument("--margen", type=int, default=20)
    ap.add_argument("--simular", action="store_true")
    args = ap.parse_args()
    extremes = json.loads(Path(args.extremos).read_text(encoding="utf-8"))["extremos"]
    limits = compute_limits(extremes, args.margen)
    for servo_id, (lo, hi) in limits.items():
        if not 0 <= lo < 2048 < hi <= 4095:
            raise SystemExit(f"FALLO: tope del ID {servo_id} invalido o sin incluir 2048: {lo}-{hi}")

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    failures = 0
    with lector.open_port(args.puerto, BAUD) as port:
        if not args.simular:
            BACKUP_DIR.mkdir(exist_ok=True)
            for servo_id in limits:
                memory = bytearray()
                for start in range(0, 70, 10):
                    memory += lector.read_registers(port, servo_id, start, 10)[0]
                (BACKUP_DIR / f"servo_id{servo_id}_antes_topes_{stamp}.json").write_text(json.dumps(
                    {"puerto": args.puerto, "baudios": BAUD, "id": servo_id,
                     "memoria_0_69": list(memory)}, indent=1))
            print(f"Copias guardadas en {BACKUP_DIR} (sufijo {stamp})")
        for servo_id, (lo, hi) in limits.items():
            raw = lector.read_registers(port, servo_id, ADDR_MIN_ANGLE, 4)[0]
            old = (int.from_bytes(raw[:2], "little"), int.from_bytes(raw[2:], "little"))
            if not args.simular:
                write_register(port, servo_id, ADDR_LOCK, 0)
                write_u16(port, servo_id, ADDR_MIN_ANGLE, lo)
                write_u16(port, servo_id, ADDR_MAX_ANGLE, hi)
                write_register(port, servo_id, ADDR_LOCK, 1)
                time.sleep(0.02)
            raw = lector.read_registers(port, servo_id, ADDR_MIN_ANGLE, 4)[0]
            new = (int.from_bytes(raw[:2], "little"), int.from_bytes(raw[2:], "little"))
            lock = lector.read_registers(port, servo_id, ADDR_LOCK, 1)[0][0]
            ok = args.simular or (new == (lo, hi) and lock == 1)
            failures += not ok
            print(f"ID {servo_id:2}: tope {old[0]:4}-{old[1]:4} -> {new[0]:4}-{new[1]:4}"
                  f" (objetivo {lo}-{hi}) bloqueo={lock} {'OK' if ok else 'REVISAR'}")

    if not args.simular and not failures:
        data = json.loads(MAP_FILE.read_text(encoding="utf-8"))
        for servo_id, (lo, hi) in limits.items():
            data["servos"][str(servo_id)]["tope_pasos"] = [lo, hi]
        data["notas"].append(f"tope_pasos: medido a mano en la pierna derecha, margen {args.margen}, "
                             f"espejo en la izquierda; escrito en dir. 9-12 el {stamp}.")
        MAP_FILE.write_text(json.dumps(data, indent=1, ensure_ascii=False), encoding="utf-8")
        print(f"Topes anotados en {MAP_FILE.name}")
    return 1 if failures else 0


if __name__ == "__main__":
    raise SystemExit(main())
