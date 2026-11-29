#!/usr/bin/env python3
"""Control de las piernas del bipedo con un mando PS5 (DualSense).

Uso:
    python mando_ps5.py --probar-mando   # muestra botones/ejes, NO toca los motores
    python mando_ps5.py --simular        # usa el mando pero NO escribe en los motores
    python mando_ps5.py                  # control real (empieza con torque APAGADO)
Opciones: --puerto COM6  --torque 500  --rapidez 600 (pasos/s)

Controles
  X (cruz)        activar torque (mantiene la postura actual)
  O (circulo)     PARADA: torque apagado en las 12
  Triangulo       cambiar modo: ESPEJO -> DERECHA -> IZQUIERDA
  Options         volver a la postura erguida (2048) despacio
  PS              salir (apaga el torque)
  Cruceta arr/ab  mas / menos rapidez
  Stick izq.  Y   cadera pitch          X  cadera roll
  Stick der.  Y   rodilla               X  cadera yaw
  Cruceta der/izq tobillo pitch (+ / -)
  R1 / L1         tobillo roll  (+ / -)

Modo ESPEJO: mueves la pierna derecha y la izquierda hace lo mismo en espejo
(4096 - pos). DERECHA / IZQUIERDA: solo esa pierna; la otra se queda quieta.
Los objetivos se recortan a los topes de mapa_articulaciones.json y se
acercan al deseado con rapidez limitada, sin saltos.
"""
import argparse
import json
import os
import time
from pathlib import Path

os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
import pygame  # noqa: E402

import leer_servo_st3215 as lector  # noqa: E402
from espejo_piernas import (ADDR_ACCELERATION, ADDR_GOAL_POSITION, ADDR_TORQUE_ENABLE,  # noqa: E402
                            ADDR_TORQUE_LIMIT, BAUD, CENTER, LEFT, RIGHT, read_position,
                            sync_write, u16, write)

MAP_FILE = Path(__file__).with_name("mapa_articulaciones.json")
JOINTS = ["cadera_pitch", "cadera_roll", "cadera_yaw", "rodilla", "tobillo_roll", "tobillo_pitch"]
MODES = ["ESPEJO", "DERECHA", "IZQUIERDA"]
DEADZONE = 0.12
LOOP_S = 0.02
SERVO_SPEED = 2000  # Limite del propio servo; la rapidez real la marca el script

# Orden SDL del DualSense en pygame 2 (compruebalo con --probar-mando)
BTN_CROSS, BTN_CIRCLE, BTN_SQUARE, BTN_TRIANGLE = 0, 1, 2, 3
BTN_PS, BTN_OPTIONS = 5, 6
BTN_L1, BTN_R1 = 9, 10
BTN_UP, BTN_DOWN, BTN_LEFT, BTN_RIGHT = 11, 12, 13, 14
AX_LX, AX_LY, AX_RX, AX_RY, AX_L2, AX_R2 = 0, 1, 2, 3, 4, 5
BUTTON_NAMES = {0: "X", 1: "O", 2: "Cuadrado", 3: "Triangulo", 4: "Create", 5: "PS", 6: "Options",
                7: "L3", 8: "R3", 9: "L1", 10: "R1", 11: "Arriba", 12: "Abajo", 13: "Izquierda",
                14: "Derecha", 15: "Touchpad", 16: "Mic"}


def load_limits():
    servos = json.loads(MAP_FILE.read_text(encoding="utf-8"))["servos"]
    return {int(k): tuple(v["tope_pasos"]) for k, v in servos.items()}


def open_controller():
    pygame.init()
    pygame.joystick.init()
    if pygame.joystick.get_count() == 0:
        raise SystemExit("FALLO: no se detecta ningun mando. Conectalo por USB o Bluetooth.")
    pad = pygame.joystick.Joystick(0)
    pad.init()
    print(f"Mando: {pad.get_name()}")
    return pad


def probe(pad):
    print("Pulsa botones y mueve sticks/gatillos. Ctrl+C para salir.")
    try:
        while True:
            for ev in pygame.event.get():
                if ev.type == pygame.JOYBUTTONDOWN:
                    print(f"boton {ev.button} ({BUTTON_NAMES.get(ev.button, '?')})")
                elif ev.type == pygame.JOYAXISMOTION and abs(ev.value) > 0.5:
                    print(f"eje {ev.axis} = {ev.value:+.2f}")
                elif ev.type == pygame.JOYHATMOTION:
                    print(f"cruceta {ev.value}")
            time.sleep(0.01)
    except KeyboardInterrupt:
        return 0


class Pad:
    """Lee el mando; los gatillos valen 0 hasta su primer movimiento (SDL da 0 al inicio)."""

    def __init__(self, pad):
        self.pad = pad
        self.trigger_seen = {AX_L2: False, AX_R2: False}

    def stick(self, axis):
        v = self.pad.get_axis(axis)
        if abs(v) < DEADZONE:
            return 0.0
        return (v - DEADZONE * (1 if v > 0 else -1)) / (1 - DEADZONE)

    def trigger(self, axis):
        v = self.pad.get_axis(axis)
        if v != 0.0:
            self.trigger_seen[axis] = True
        if not self.trigger_seen[axis]:
            return 0.0
        return max(0.0, (v + 1) / 2 - 0.05) / 0.95

    def button(self, b):
        return self.pad.get_button(b)

    def joint_rates(self):
        """Velocidad pedida por articulacion (-1..1), en el marco de la pierna derecha."""
        return [
            -self.stick(AX_LY),                               # cadera pitch
            self.stick(AX_LX),                                # cadera roll
            self.stick(AX_RX),                                # cadera yaw
            -self.stick(AX_RY),                               # rodilla
            self.button(BTN_R1) - self.button(BTN_L1),        # tobillo roll
            # tobillo pitch: cruceta der/izq. Los gatillos R2/L2 de este mando dan +1.0
            # fijo en Windows (se anulan entre si), por eso no se usan.
            self.button(BTN_RIGHT) - self.button(BTN_LEFT),
        ]


def torque(port, ids, on, targets=None):
    for i in ids:
        if on:
            write(port, i, ADDR_GOAL_POSITION, u16(round(targets[i])) + u16(0) + u16(SERVO_SPEED))
        write(port, i, ADDR_TORQUE_ENABLE, [1 if on else 0])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--puerto", default="COM6")
    ap.add_argument("--probar-mando", action="store_true")
    ap.add_argument("--simular", action="store_true")
    ap.add_argument("--torque", type=int, default=500, help="limite 0-1000 (500 = 50%%)")
    ap.add_argument("--rapidez", type=float, default=600, help="pasos/s a tope de stick (600 ~ 53 grados/s)")
    ap.add_argument("--duracion", type=float, default=0, help="segundos; 0 = hasta PS o Ctrl+C")
    args = ap.parse_args()

    pad_raw = open_controller()
    if args.probar_mando:
        return probe(pad_raw)
    pad = Pad(pad_raw)
    limits = load_limits()
    clamp = lambda i, v: max(limits[i][0], min(limits[i][1], v))  # noqa: E731
    print(__doc__.split("Controles")[1].split("Modo ESPEJO")[0])

    with lector.open_port(args.puerto, BAUD) as port:
        try:
            current = {i: read_position(port, i) for i in RIGHT + LEFT}
        except RuntimeError as exc:
            raise SystemExit(f"FALLO: no responden los 12 servos ({exc}).\n"
                             "Revisa que la fuente de 12 V este encendida y el bus conectado.")
        outside = {i: p for i, p in current.items() if not limits[i][0] <= p <= limits[i][1]}
        if outside:
            print(f"AVISO: fuera de los topes (se acercaran despacio al activar): {outside}")
        target = {i: float(p) for i, p in current.items()}
        desired = {i: float(clamp(i, p)) for i, p in current.items()}

        if not args.simular:
            for i in RIGHT + LEFT:
                write(port, i, ADDR_TORQUE_ENABLE, [0])
                write(port, i, ADDR_TORQUE_LIMIT, u16(args.torque))
                write(port, i, ADDR_ACCELERATION, [50])
        enabled = False
        mode = 0
        scale = 0.5
        prev = {}
        last_print = 0.0
        last = start = time.monotonic()
        print("Torque APAGADO. Pulsa X para activar. Modo ESPEJO, rapidez 50%."
              + ("  [SIMULACION: no se escribe en los motores]" if args.simular else ""))
        try:
            while True:
                pygame.event.pump()
                if pygame.joystick.get_count() == 0:
                    print("Mando desconectado.")
                    break
                now = time.monotonic()
                if args.duracion and now - start > args.duracion:
                    print("Tiempo cumplido.")
                    break
                dt = min(now - last, 0.1)
                last = now

                pressed = {b: pad.button(b) for b in
                           (BTN_CROSS, BTN_CIRCLE, BTN_TRIANGLE, BTN_OPTIONS, BTN_PS, BTN_UP, BTN_DOWN)}
                edge = {b: v and not prev.get(b) for b, v in pressed.items()}
                prev = pressed

                if edge[BTN_PS]:
                    print("Salir.")
                    break
                if edge[BTN_CIRCLE] and enabled:
                    if not args.simular:
                        torque(port, RIGHT + LEFT, False)
                    enabled = False
                    print("PARADA: torque apagado.")
                if edge[BTN_CROSS] and not enabled:
                    current = {i: read_position(port, i) for i in RIGHT + LEFT}
                    target = {i: float(p) for i, p in current.items()}
                    desired = {i: float(clamp(i, p)) for i, p in current.items()}
                    if not args.simular:
                        torque(port, RIGHT + LEFT, True, target)
                    enabled = True
                    print("Torque ACTIVADO.")
                if edge[BTN_TRIANGLE]:
                    mode = (mode + 1) % len(MODES)
                    print(f"Modo {MODES[mode]}")
                if edge[BTN_UP] or edge[BTN_DOWN]:
                    scale = min(1.0, scale + 0.25) if edge[BTN_UP] else max(0.25, scale - 0.25)
                    print(f"Rapidez {scale:.0%}")
                if edge[BTN_OPTIONS]:
                    desired = {i: float(CENTER) for i in desired}
                    print("Volviendo a la postura erguida...")

                if enabled:
                    step = args.rapidez * scale * dt
                    rates = pad.joint_rates()
                    for n, rate in enumerate(rates):
                        r, l = RIGHT[n], LEFT[n]
                        if MODES[mode] in ("ESPEJO", "DERECHA"):
                            desired[r] = clamp(r, desired[r] + rate * step)
                        if MODES[mode] == "IZQUIERDA":
                            desired[l] = clamp(l, desired[l] - rate * step)  # mismo sentido fisico
                        if MODES[mode] == "ESPEJO":
                            desired[l] = clamp(l, 4096 - desired[r])
                    max_move = args.rapidez * dt
                    for i in target:
                        delta = desired[i] - target[i]
                        target[i] += max(-max_move, min(max_move, delta))
                    if not args.simular:
                        sync_write(port, ADDR_GOAL_POSITION,
                                   {i: u16(round(t)) + u16(0) + u16(SERVO_SPEED) for i, t in target.items()})

                if now - last_print > 0.5:
                    last_print = now
                    estado = "ON " if enabled else "OFF"
                    print(f"[{estado} {MODES[mode]:9} {scale:.0%}] der "
                          + " ".join(f"{round(target[i]):4}" for i in RIGHT)
                          + " | izq " + " ".join(f"{round(target[i]):4}" for i in LEFT), flush=True)
                time.sleep(LOOP_S)
        except KeyboardInterrupt:
            print("\nCtrl+C")
        finally:
            if not args.simular:
                try:
                    torque(port, RIGHT + LEFT, False)
                except Exception as exc:  # noqa: BLE001
                    print(f"No se pudo apagar el torque de todos: {exc}")
                print("Torque APAGADO en las 12.")
            pygame.quit()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
