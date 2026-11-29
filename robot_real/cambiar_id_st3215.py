#!/usr/bin/env python3
"""Cambia el ID de UN servo ST3215/STS3215 conectado solo en el bus.

Uso:  python cambiar_id_st3215.py ID_NUEVO [COMx]

Pasos: escanea (exige un unico servo), guarda copia de la memoria en
backups_servos/, desactiva torque, desbloquea EEPROM (dir. 55 = 0),
escribe el ID (dir. 5), bloquea EEPROM con el ID nuevo (dir. 55 = 1)
y verifica que responde el ID nuevo y no el viejo.
Las lecturas usan las funciones de leer_servo_st3215.py.
"""
import json
import sys
import time
from datetime import datetime
from pathlib import Path

import serial
from serial.tools import list_ports

import leer_servo_st3215 as lector

BAUD = 1_000_000
INST_WRITE = 0x03
ADDR_ID = 5
ADDR_TORQUE_ENABLE = 40
ADDR_LOCK = 55
BACKUP_DIR = Path(__file__).with_name("backups_servos")


def write_register(port, servo_id, address, value):
    body = bytes((servo_id, 4, INST_WRITE, address, value))
    packet = b"\xff\xff" + body + bytes((lector.checksum(body),))
    port.reset_input_buffer()
    port.write(packet)
    port.flush()
    try:
        status = lector.read_status(port, servo_id, packet, lector.READ_TIMEOUT_S)
    except lector.ChecksumError:
        status = None
    time.sleep(0.02)
    return status


def find_port(arg):
    if arg:
        return arg
    ports = lector.find_candidate_ports(list_ports.comports())
    if len(ports) != 1:
        raise SystemExit(f"FALLO: se esperaba una placa CH34x, hay {len(ports)}. Indica el puerto.")
    return ports[0].device


def scan_ids(port):
    return [i for i in lector.SCAN_IDS if lector.ping(port, i)]


def main():
    if len(sys.argv) < 2 or not sys.argv[1].isdigit():
        print(__doc__)
        return 1
    new_id = int(sys.argv[1])
    if not 0 <= new_id <= 253:
        raise SystemExit("FALLO: el ID debe estar entre 0 y 253.")
    port_name = find_port(sys.argv[2] if len(sys.argv) > 2 else None)

    with lector.open_port(port_name, BAUD) as port:
        print(f"Escaneando {port_name} a {BAUD} baudios...")
        found = scan_ids(port)
        if len(found) != 1:
            raise SystemExit(f"FALLO: deben responder exactamente 1 servo, responden {found}. "
                             "Deja solo el motor a configurar.")
        old_id = found[0]
        print(f"Servo encontrado con ID {old_id}.")
        if old_id == new_id:
            print("Ya tiene ese ID: no hay nada que cambiar.")
            return 0

        memory = bytearray()
        for start in range(0, 70, 10):
            data, _ = lector.read_registers(port, old_id, start, 10)
            memory += data
        BACKUP_DIR.mkdir(exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        backup = BACKUP_DIR / f"servo_id{old_id}_antes_id{new_id}_{stamp}.json"
        backup.write_text(json.dumps({"puerto": port_name, "baudios": BAUD, "id": old_id,
                                      "memoria_0_69": list(memory)}, indent=1))
        print(f"Copia de la memoria guardada en {backup}")

        write_register(port, old_id, ADDR_TORQUE_ENABLE, 0)
        write_register(port, old_id, ADDR_LOCK, 0)
        write_register(port, old_id, ADDR_ID, new_id)
        write_register(port, new_id, ADDR_LOCK, 1)
        time.sleep(0.05)

        ok_new = lector.ping(port, new_id, lector.READ_TIMEOUT_S)
        ok_old = lector.ping(port, old_id, lector.READ_TIMEOUT_S)
        lock, _ = lector.read_registers(port, new_id, ADDR_LOCK, 1) if ok_new else (b"?", 0)
        stored_id, _ = lector.read_registers(port, new_id, ADDR_ID, 1) if ok_new else (b"?", 0)

    print(f"Responde ID {new_id}: {'si' if ok_new else 'NO'}")
    print(f"Responde ID {old_id}: {'si' if ok_old else 'no'}")
    if ok_new and not ok_old:
        print(f"Registro ID (dir. 5) = {stored_id[0]}, bloqueo EEPROM (dir. 55) = {lock[0]}")
        print(f"OK: ID cambiado {old_id} -> {new_id}. Apaga y enciende la fuente y vuelve a escanear "
              "para confirmar que persiste.")
        return 0
    print("FALLO: el cambio no se confirmo. No reintentes a ciegas; revisa con leer_servo_st3215.py.")
    return 1


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (serial.SerialException, RuntimeError) as exc:
        print(f"FALLO de comunicacion: {exc}")
        sys.exit(1)
