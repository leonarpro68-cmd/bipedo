#!/usr/bin/env python3
"""Identifica un servo ST3215/STS3215 (version 12 V o 7.4 V) leyendo su memoria.

SOLO LECTURA: el script unicamente envia paquetes PING (0x01) y READ (0x02).
No existe en este archivo ninguna funcion que construya WRITE, REG_WRITE,
SYNC_WRITE ni RESET; send_packet() rechaza cualquier otra instruccion.

Uso:  python leer_servo_st3215.py [COMx]
Requiere: pip install pyserial
"""
import sys
import time

import serial
from serial.tools import list_ports

BAUDRATES = (1_000_000, 500_000, 115_200)
SCAN_IDS = range(0, 254)
INST_PING = 0x01
INST_READ = 0x02
ALLOWED_INSTRUCTIONS = {INST_PING, INST_READ}

WCH_VID = 0x1A86  # Fabricante de los chips CH340/CH343
SCAN_TIMEOUT_S = 0.012
READ_TIMEOUT_S = 0.10
READ_ATTEMPTS = 3
ONLY_SENT_FRAME = object()  # Solo se recibio una trama identica a la enviada

STATUS_ERRORS = {
    0x01: "voltaje fuera de rango",
    0x02: "sensor de angulo",
    0x04: "sobretemperatura",
    0x08: "sobrecorriente",
    0x20: "sobrecarga",
}

CAUSAS = """Causas probables, de mas a menos comun:
  1. Fuente de 12 V apagada o mal conectada: el servo no se alimenta por USB.
  2. Jumper en A: debe estar en B (USB <-> servo).
  3. Cable del servo suelto o conectado a un conector equivocado.
  4. Puerto COM equivocado: prueba  python leer_servo_st3215.py COMx
  5. Baudios no estandar: el servo podria estar configurado a otra velocidad."""


class ChecksumError(Exception):
    """Llego una trama completa, pero su checksum no coincide."""


def checksum(body):
    return ~sum(body) & 0xFF


def send_packet(port, servo_id, instruction, params=b""):
    if instruction not in ALLOWED_INSTRUCTIONS:
        raise ValueError("Este script es de solo lectura")
    body = bytes((servo_id, len(params) + 2, instruction)) + bytes(params)
    packet = b"\xff\xff" + body + bytes((checksum(body),))
    port.reset_input_buffer()
    port.write(packet)
    port.flush()
    return packet


def read_status(port, servo_id, sent, timeout):
    """Devuelve (error, parametros), None si no hay respuesta o ONLY_SENT_FRAME.

    Lanza ChecksumError si llega una trama de este ID con checksum incorrecto.
    Una trama identica a la enviada puede ser eco o una respuesta real: si no
    llega nada mas, se devuelve ONLY_SENT_FRAME para que decida quien llama.
    """
    deadline = time.monotonic() + timeout
    data = bytearray()
    saw_sent_frame = False
    while time.monotonic() < deadline:
        data += port.read(port.in_waiting or 1)
        if not saw_sent_frame and data.startswith(sent):
            del data[: len(sent)]
            saw_sent_frame = True
        start = data.find(b"\xff\xff")
        if start < 0 or len(data) < start + 4:
            continue
        frame_id, length = data[start + 2], data[start + 3]
        end = start + 4 + length
        if len(data) < end:
            continue
        if frame_id != servo_id or length < 2:
            del data[: start + 1]  # Cabecera falsa o ruido: sigue buscando
            continue
        if checksum(data[start + 2 : end - 1]) != data[end - 1]:
            raise ChecksumError(bytes(data[start:end]).hex(" "))
        return data[start + 4], bytes(data[start + 5 : end - 1])
    return ONLY_SENT_FRAME if saw_sent_frame else None


def ping(port, servo_id, timeout=SCAN_TIMEOUT_S):
    sent = send_packet(port, servo_id, INST_PING)
    status = read_status(port, servo_id, sent, timeout)
    if status is not ONLY_SENT_FRAME:
        return status is not None
    # La respuesta de un servo con error de voltaje (bit 0) es identica al PING
    # enviado. Una lectura de 2 bytes distingue a ese servo de un simple eco.
    sent = send_packet(port, servo_id, INST_READ, (3, 2))
    status = read_status(port, servo_id, sent, timeout)
    return status is not None and status is not ONLY_SENT_FRAME


def read_registers(port, servo_id, address, count):
    """Lee `count` bytes con reintentos. Devuelve (bytes, byte_de_error)."""
    problem = "sin respuesta"
    for _ in range(READ_ATTEMPTS):
        sent = send_packet(port, servo_id, INST_READ, (address, count))
        try:
            status = read_status(port, servo_id, sent, READ_TIMEOUT_S)
        except ChecksumError as exc:
            problem = f"checksum incorrecto ({exc})"
            continue
        if status is None or status is ONLY_SENT_FRAME:
            continue
        error, params = status
        if len(params) == count:
            return params, error
        problem = f"longitud inesperada ({len(params)} bytes en vez de {count})"
    raise RuntimeError(f"lectura de dir. {address} (x{count}): {problem}")


def find_candidate_ports(all_ports):
    return [
        p for p in all_ports
        if p.vid == WCH_VID or "CH34" in (p.description or "").upper()
    ]


def scan(port_name):
    """Prueba cada velocidad en un puerto. Devuelve (baudios, [ids], checksums_malos)."""
    bad_checksums = 0
    for baud in BAUDRATES:
        print(f"  {port_name} a {baud} baudios: escaneando IDs 0-253...", flush=True)
        with open_port(port_name, baud) as port:
            found = []
            for servo_id in SCAN_IDS:
                try:
                    if ping(port, servo_id):
                        found.append(servo_id)
                except ChecksumError:
                    bad_checksums += 1
        if found:
            return baud, found, bad_checksums
    return None, [], bad_checksums


def open_port(port_name, baud):
    port = serial.Serial()
    port.port = port_name
    port.baudrate = baud
    port.timeout = 0.002
    port.write_timeout = 0.2
    port.dtr = False  # Sin pulsos de control al abrir el puerto
    port.rts = False
    port.open()
    return port


def describe_errors(error):
    names = [text for bit, text in STATUS_ERRORS.items() if error & bit]
    return ", ".join(names) or f"0x{error:02X}"


def print_table(rows):
    width = max(len(name) for name, _ in rows)
    print(f"\n{'Parametro':<{width}}  Valor")
    print(f"{'-' * width}  {'-' * 34}")
    for name, value in rows:
        print(f"{name:<{width}}  {value}")


def interpret(max_v_raw, current_v_raw):
    print("\nInterpretacion:")
    if 130 <= max_v_raw <= 150:
        print(f"  Voltaje maximo {max_v_raw / 10:.1f} V -> probablemente version de 12 V (30 kg-cm).")
    elif 80 <= max_v_raw <= 90:
        print(f"  Voltaje maximo {max_v_raw / 10:.1f} V -> probablemente version de 7.4 V (19.5 kg-cm).")
        if current_v_raw > max_v_raw:
            print(f"  ATENCION: esta recibiendo {current_v_raw / 10:.1f} V, por encima de su maximo.")
            print("  Apaga la fuente hasta confirmar la version del servo.")
    else:
        print(f"  Voltaje maximo {max_v_raw / 10:.1f} V -> fuera de los rangos esperados: no concluyente.")
    print("  Es una pista, no una garantia: el limite es un registro configurable y pudo")
    print("  cambiarse. Confirmalo con la etiqueta del servo o los datos del vendedor.")


def report(port_name, baud, servo_id):
    with open_port(port_name, baud) as port:
        firmware, err1 = read_registers(port, servo_id, 0, 3)
        model, err2 = read_registers(port, servo_id, 3, 2)
        limits, err3 = read_registers(port, servo_id, 14, 4)
        live, err4 = read_registers(port, servo_id, 62, 2)

    model_number = int.from_bytes(model, "little")
    max_v, min_v = limits[0], limits[1]
    max_torque = int.from_bytes(limits[2:4], "little")
    current_v, temperature = live

    print_table([
        ("Puerto / baudios", f"{port_name} / {baud}"),
        ("ID", str(servo_id)),
        ("Modelo (dir. 3-4)", f"{model_number} (0x{model_number:04X})"),
        ("Firmware (dir. 0-2)", " ".join(str(b) for b in firmware)),
        ("Voltaje maximo (dir. 14)", f"{max_v} -> {max_v / 10:.1f} V"),
        ("Voltaje minimo (dir. 15)", f"{min_v} -> {min_v / 10:.1f} V"),
        ("Torque maximo (dir. 16-17)", str(max_torque)),
        ("Voltaje actual (dir. 62)", f"{current_v} -> {current_v / 10:.1f} V"),
        ("Temperatura actual (dir. 63)", f"{temperature} C"),
    ])
    error = err1 | err2 | err3 | err4
    if error:
        print(f"\nEl servo indica error en su estado: {describe_errors(error)}.")
    interpret(max_v, current_v)


def main():
    all_ports = sorted(list_ports.comports(), key=lambda p: p.device)
    print("Puertos COM detectados:")
    for p in all_ports:
        vid_pid = f"{p.vid:04X}:{p.pid:04X}" if p.vid is not None else "sin VID/PID"
        print(f"  {p.device}: {p.description} [{vid_pid}]")
    if not all_ports:
        print("  (ninguno)")

    if len(sys.argv) > 1:
        names = [sys.argv[1]]
    else:
        names = [p.device for p in find_candidate_ports(all_ports)]
    if not names:
        print("\nFALLO: no se detecto ninguna placa con chip CH340/CH343.")
        print("Causas probables: cable USB desconectado o solo de carga, placa sin")
        print("alimentar por USB o driver WCH sin instalar (revisa el Administrador")
        print("de dispositivos). Si la placa usa otro puerto: python leer_servo_st3215.py COMx")
        return 1
    print(f"\nPuerto(s) a probar: {', '.join(names)}")

    open_failures = 0
    any_bad_checksum = 0
    for name in names:
        try:
            baud, found, bad_checksums = scan(name)
        except serial.SerialException as exc:
            open_failures += 1
            print(f"  No se pudo usar {name}: {exc}")
            print("  Causa probable: puerto inexistente o abierto por otro programa.")
            continue
        any_bad_checksum += bad_checksums
        if not found:
            continue
        print(f"\nServo(s) que responden: ID {', '.join(map(str, found))} a {baud} baudios")
        if len(found) > 1:
            print("AVISO: se esperaba un unico servo; se muestra el primero.")
        try:
            report(name, baud, found[0])
        except (RuntimeError, serial.SerialException) as exc:
            print(f"\nFALLO al leer los registros: {exc}")
            print("Causa probable: conexion intermitente, ruido en el bus o alimentacion inestable.")
            return 1
        return 0

    if open_failures == len(names):
        return 1
    print("\nFALLO: ningun servo respondio en ningun baudio.")
    if any_bad_checksum:
        print(f"Se recibieron {any_bad_checksum} tramas con checksum incorrecto: hay comunicacion")
        print("pero con errores; sospecha de baudios, cable o ruido en el bus.")
    print(CAUSAS)
    return 1


if __name__ == "__main__":
    sys.exit(main())
