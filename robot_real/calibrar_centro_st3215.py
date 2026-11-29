#!/usr/bin/env python3
"""Calibra servos ST3215/STS3215 para que su posicion ACTUAL lea 2048 (centro).

Uso:  python calibrar_centro_st3215.py COMx ID [ID ...]

No mueve los motores: usa la funcion de calibracion del firmware Feetech
(escribir 128 en el registro 40), con EEPROM desbloqueada y luego bloqueada.
Antes guarda copia de la memoria 0-69 de cada servo en backups_servos/.
Deja el torque desactivado (40 = 0) al terminar.
"""
import json
import sys
import time
from datetime import datetime

import leer_servo_st3215 as lector
from cambiar_id_st3215 import BACKUP_DIR, write_register

BAUD = 1_000_000
ADDR_OFFSET = 31
ADDR_TORQUE_ENABLE = 40
ADDR_LOCK = 55
ADDR_POSITION = 56
CALIBRATE_MIDDLE = 128
TOLERANCE = 3


def read_u16(port, servo_id, address):
    return int.from_bytes(lector.read_registers(port, servo_id, address, 2)[0], "little")


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return 1
    port_name = sys.argv[1]
    ids = [int(a) for a in sys.argv[2:]]
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    BACKUP_DIR.mkdir(exist_ok=True)
    failures = 0
    with lector.open_port(port_name, BAUD) as port:
        for servo_id in ids:  # Copia de todos antes de escribir nada
            memory = bytearray()
            for start in range(0, 70, 10):
                memory += lector.read_registers(port, servo_id, start, 10)[0]
            path = BACKUP_DIR / f"servo_id{servo_id}_antes_calibrar_centro_{stamp}.json"
            path.write_text(json.dumps({"puerto": port_name, "baudios": BAUD, "id": servo_id,
                                        "memoria_0_69": list(memory)}, indent=1))
        print(f"Copias guardadas en {BACKUP_DIR} (sufijo {stamp})")

        for servo_id in ids:
            before = read_u16(port, servo_id, ADDR_POSITION)
            ofs_before = read_u16(port, servo_id, ADDR_OFFSET)
            write_register(port, servo_id, ADDR_LOCK, 0)
            write_register(port, servo_id, ADDR_TORQUE_ENABLE, CALIBRATE_MIDDLE)
            time.sleep(0.1)
            write_register(port, servo_id, ADDR_TORQUE_ENABLE, 0)
            write_register(port, servo_id, ADDR_LOCK, 1)
            time.sleep(0.05)
            after = read_u16(port, servo_id, ADDR_POSITION)
            ofs_after = read_u16(port, servo_id, ADDR_OFFSET)
            torque = lector.read_registers(port, servo_id, ADDR_TORQUE_ENABLE, 1)[0][0]
            lock = lector.read_registers(port, servo_id, ADDR_LOCK, 1)[0][0]
            ok = abs(after - 2048) <= TOLERANCE and torque == 0 and lock == 1
            failures += not ok
            print(f"ID {servo_id:2}: posicion {before:4} -> {after:4} | offset {ofs_before:4} -> "
                  f"{ofs_after:4} | torque={torque} bloqueo={lock} | {'OK' if ok else 'REVISAR'}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
