"""Mueve la pierna derecha (6 STS3215 de 7.4 V) con el mando PS5 y muestra la carga en vivo.

Pensado para grabar el video: en pantalla salen, por servo, el angulo, la carga (% de PWM),
el par estimado, la corriente, la temperatura y el voltaje, mas el maximo de carga desde el
arranque. Todo se guarda tambien en registros/pierna_<fecha>.csv.

Uso (env conda unitree_rl_mjlab):
  python pierna_mando.py --escanear            # lista los IDs que responden
  python pierna_mando.py --ids 1,2,3,4,5,6     # orden: hip_pitch,hip_roll,hip_yaw,knee,ankle_roll,ankle_pitch
  python pierna_mando.py --prueba              # sin hardware: bus y mando simulados

Mando (velocidad: el stick mueve, soltarlo deja la pierna quieta donde esta):
  stick izq.  arriba/abajo  -> cadera cabeceo (hip_pitch)   izq/der -> cadera balanceo (hip_roll)
  stick der.  arriba/abajo  -> rodilla (knee)
  cruceta     arriba/abajo  -> tobillo cabeceo, el pie (ankle_pitch)
              izq/der       -> tobillo balanceo (ankle_roll)
  L1 / R1                   -> cadera giro (hip_yaw)
  triangulo  -> volver despacio a la pose del arranque
  circulo    -> congelar: objetivo = posicion actual
  X          -> poner a cero los maximos de carga
  options    -> salir (la pierna se queda sujeta; con --soltar-al-salir se suelta)

Seguridad: arranca con el objetivo = posicion actual (sin saltos), limita cada articulacion
a +-limite grados desde la pose de arranque y la velocidad a --vel-max grados/s.
"""

from __future__ import annotations

import argparse
import csv
import math
import sys
import time
from datetime import datetime
from pathlib import Path

AQUI = Path(__file__).resolve().parent
sys.path.insert(0, str(Path.home() / "unitree_rl_mjlab"))  # mando_ps5.py

ARTICULACIONES = ["hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_roll", "ankle_pitch"]
PAR_BLOQUEO = 19.5 * 9.81 / 100  # N m: 19.5 kg cm a 7.4 V (hoja del STS3215 7.4 V)
V_NOMINAL = 7.4
TICKS_POR_GRADO = 4096 / 360.0

# Registros STS3215 (protocolo STS, protocol_end = 0).
ADDR_LIM_MIN, ADDR_LIM_MAX, ADDR_PAR_MAX = 9, 11, 48  # limites de angulo (EEPROM) y limite de par
ADDR_MODO, ADDR_TORQUE, ADDR_ACC, ADDR_OBJETIVO, ADDR_VEL = 33, 40, 41, 42, 46
ADDR_LECTURA, LARGO_LECTURA = 56, 15  # 56 pos, 58 vel, 60 carga, 62 V, 63 temp, ..., 69 corriente
ERRORES = ((0x01, "voltaje"), (0x02, "sensor"), (0x04, "temperatura"), (0x08, "corriente"),
           (0x10, "angulo"), (0x20, "sobrecarga"))


# --------------------------------------------------------------------------- bus


class Bus:
  def __init__(self, puerto: str, baud: int):
    import scservo_sdk as scs
    self.scs = scs
    self.ph = scs.PortHandler(puerto)
    if not self.ph.openPort():
      sys.exit(f"No pude abrir {puerto}. Esta conectado el adaptador? (ls /dev/ttyACM*)")
    if not self.ph.setBaudRate(baud):
      sys.exit(f"No pude fijar {baud} baudios en {puerto}")
    self.pk = scs.PacketHandler(0)
    self.sync = scs.GroupSyncWrite(self.ph, self.pk, ADDR_OBJETIVO, 2)

  def ping(self, i: int) -> bool:
    return self.pk.ping(self.ph, i)[1] == self.scs.COMM_SUCCESS

  def escribir1(self, i, addr, v):
    self.pk.write1ByteTxRx(self.ph, i, addr, v)

  def escribir2(self, i, addr, v):
    self.pk.write2ByteTxRx(self.ph, i, addr, v)

  def leer1(self, i, addr) -> int:
    return self.pk.read1ByteTxRx(self.ph, i, addr)[0]

  def leer2(self, i, addr) -> int:
    return self.pk.read2ByteTxRx(self.ph, i, addr)[0]

  def leer_estado(self, i: int) -> dict | None:
    datos, res, err = self.pk.readTxRx(self.ph, i, ADDR_LECTURA, LARGO_LECTURA)
    if res != self.scs.COMM_SUCCESS or len(datos) < LARGO_LECTURA:
      return None
    w = lambda k: datos[k] | (datos[k + 1] << 8)  # noqa: E731
    carga = w(4)
    return {
      "pos": w(0) & 0x7FFF if not w(0) & 0x8000 else -(w(0) & 0x7FFF),
      "carga": (carga & 0x3FF) / 10.0 * (-1 if carga & 0x400 else 1),  # % de PWM
      "volt": datos[6] / 10.0,
      "temp": datos[7],
      "corriente": (w(13) & 0x7FFF) * 6.5e-3,  # A
      "error": err,
    }

  def mandar_objetivos(self, objetivos: dict[int, int]):
    self.sync.clearParam()
    for i, t in objetivos.items():
      self.sync.addParam(i, [t & 0xFF, (t >> 8) & 0xFF])
    self.sync.txPacket()

  def cerrar(self):
    self.ph.closePort()


class BusSimulado:
  """Para probar el programa sin servos: siguen el objetivo con algo de retraso."""

  def __init__(self, *_):
    self.pos = {i: 2048 + 37 * i for i in range(1, 7)}
    self.obj = dict(self.pos)
    self.par = {}

  def ping(self, i):
    return i in self.pos

  def escribir1(self, i, addr, v):
    pass

  def escribir2(self, i, addr, v):
    if addr == ADDR_OBJETIVO:
      self.obj[i] = v

  def leer1(self, i, addr):
    return 0

  def leer2(self, i, addr):
    return {ADDR_LIM_MIN: 0, ADDR_LIM_MAX: 4095, ADDR_PAR_MAX: 1000}[addr]

  def leer_estado(self, i):
    self.pos[i] += int(0.3 * (self.obj[i] - self.pos[i]))
    return {"pos": self.pos[i], "carga": 8.0 + i, "volt": 7.6, "temp": 31, "corriente": 0.05 * i, "error": 0}

  def mandar_objetivos(self, objetivos):
    self.obj.update(objetivos)

  def cerrar(self):
    pass


# --------------------------------------------------------------------------- mando


class MandoSimulado:
  nombre, ruta = "simulado", "-"

  def __init__(self):
    self.t0 = time.time()

  def eje_crudo(self, code):
    return None

  def eje(self, code):
    from evdev import ecodes
    # Mueve la rodilla con un seno los primeros segundos, para ver algo en la prueba.
    return 0.8 * math.sin(time.time() - self.t0) if code == ecodes.ABS_RY else 0.0

  def boton(self, code):
    from evdev import ecodes
    return code == ecodes.BTN_START and time.time() - self.t0 > 6

  def cerrar(self):
    pass


def cruceta(mando, code) -> float:
  """Cruceta en -1, 0 o +1 (valor crudo; el DualSense la da como eje HAT de -1..1)."""
  v = mando.eje_crudo(code)
  return 0.0 if v is None else float(max(-1, min(1, v)))


# --------------------------------------------------------------------------- principal


def main() -> None:
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("--puerto", default="/dev/ttyACM0")
  ap.add_argument("--baud", type=int, default=1_000_000)
  ap.add_argument("--ids", default="1,2,3,4,5,6", help="IDs en el orden " + ",".join(ARTICULACIONES))
  ap.add_argument("--escanear", action="store_true", help="listar los IDs que responden y salir")
  ap.add_argument("--vel-max", type=float, default=60.0, help="grados/s con el stick a fondo")
  ap.add_argument("--limite", type=float, default=70.0, help="grados maximos desde la pose de arranque")
  ap.add_argument("--invertir", default="", help="articulaciones cuyo mando va al reves, p.ej. knee,hip_roll")
  ap.add_argument("--soltar-al-salir", action="store_true", help="quitar el par al salir (la pierna cae)")
  ap.add_argument("--prueba", action="store_true", help="sin hardware: bus y mando simulados")
  a = ap.parse_args()

  bus = BusSimulado() if a.prueba else Bus(a.puerto, a.baud)

  if a.escanear:
    vistos = [i for i in range(0, 254) if bus.ping(i)]
    print(f"IDs que responden en {a.puerto} a {a.baud}: {vistos or 'ninguno'}")
    if not vistos:
      print("  -> Tienen alimentacion los servos? El USB solo alimenta el adaptador, no los motores.")
    bus.cerrar()
    return

  ids = [int(x) for x in a.ids.split(",")]
  if len(ids) != 6:
    sys.exit("--ids necesita 6 IDs, en el orden " + ",".join(ARTICULACIONES))
  faltan = [i for i in ids if not bus.ping(i)]
  if faltan:
    sys.exit(f"No responden los IDs {faltan}. Prueba: python pierna_mando.py --escanear")
  modos = {i: bus.leer1(i, ADDR_MODO) for i in ids}
  if any(modos.values()):
    sys.exit(f"Algun servo no esta en modo posicion (registro 33 = 0): {modos}")

  # Limites de angulo grabados en el servo: el servo ignora objetivos fuera de ellos, asi que
  # el objetivo tampoco debe salirse (si no, se acumula y el mando parece no responder).
  lim_servo = {i: (bus.leer2(i, ADDR_LIM_MIN), bus.leer2(i, ADDR_LIM_MAX)) for i in ids}
  avisos = []
  for n, i in zip(ARTICULACIONES, ids):
    par_max = bus.leer2(i, ADDR_PAR_MAX)
    if par_max < 1000:
      avisos.append(f"{n} (ID {i}): limite de par al {par_max / 10:.0f} % (registro 48), no da todo su par")

  # Arranque sin saltos: objetivo = donde esta, luego par.
  inicio = {}
  for i in ids:
    e = bus.leer_estado(i)
    if e is None:
      sys.exit(f"No pude leer el servo {i}")
    inicio[i] = e["pos"]
    bus.escribir2(i, ADDR_OBJETIVO, inicio[i])
    bus.escribir1(i, ADDR_ACC, 50)
    bus.escribir2(i, ADDR_VEL, int(a.vel_max * 2 * TICKS_POR_GRADO))  # tope por si el lazo se cuelga
    bus.escribir1(i, ADDR_TORQUE, 1)
  objetivo = {i: float(inicio[i]) for i in ids}

  if a.prueba:
    mando = MandoSimulado()
  else:
    from mando_ps5 import MandoPS5
    mando = MandoPS5()
    mando.eje_crudo = lambda code: mando._ejes.get(code)  # noqa: SLF001
  from evdev import ecodes as E

  invertidos = {x.strip() for x in a.invertir.split(",") if x.strip()}
  maximo = {i: 0.0 for i in ids}
  (AQUI / "registros").mkdir(exist_ok=True)
  ruta_csv = AQUI / "registros" / f"pierna_{datetime.now():%Y-%m-%d_%H-%M-%S}.csv"
  f_csv = open(ruta_csv, "w", newline="")
  w_csv = csv.writer(f_csv)
  w_csv.writerow(["t"] + [f"{n}_{c}" for n in ARTICULACIONES
                          for c in ("obj_deg", "pos_deg", "carga_pct", "par_Nm", "corriente_A", "temp_C", "volt_V", "error")])

  dt = 0.02
  t0 = time.time()
  ultimo_dibujo = 0.0
  volviendo = False
  print("\033[2J", end="")
  try:
    while True:
      ciclo = time.time()
      if mando.boton(E.BTN_START):
        break
      if mando.boton(E.BTN_SOUTH):
        maximo = {i: 0.0 for i in ids}
      if mando.boton(E.BTN_NORTH):
        volviendo = True

      entrada = {
        "hip_pitch": mando.eje(E.ABS_Y),
        "hip_roll": mando.eje(E.ABS_X),
        "knee": mando.eje(E.ABS_RY),
        # Cruceta: HAT0Y vale -1 arriba y +1 abajo; HAT0X -1 izquierda y +1 derecha.
        "ankle_pitch": -cruceta(mando, E.ABS_HAT0Y),
        "hip_yaw": float(mando.boton(E.BTN_TR)) - float(mando.boton(E.BTN_TL)),
        "ankle_roll": cruceta(mando, E.ABS_HAT0X),
      }
      if any(abs(v) > 0 for v in entrada.values()):
        volviendo = False

      estados = {i: bus.leer_estado(i) for i in ids}
      if mando.boton(E.BTN_EAST):
        volviendo = False
        objetivo = {i: float(estados[i]["pos"]) if estados[i] else objetivo[i] for i in ids}

      paso = a.vel_max * TICKS_POR_GRADO * dt
      lim = a.limite * TICKS_POR_GRADO
      for n, i in zip(ARTICULACIONES, ids):
        if volviendo:
          objetivo[i] += max(-paso, min(paso, inicio[i] - objetivo[i]))
        else:
          objetivo[i] += paso * entrada[n] * (-1 if n in invertidos else 1)
        objetivo[i] = max(inicio[i] - lim, min(inicio[i] + lim, objetivo[i]))
        objetivo[i] = max(lim_servo[i][0], min(lim_servo[i][1], objetivo[i]))
      bus.mandar_objetivos({i: int(round(objetivo[i])) for i in ids})

      fila = [round(ciclo - t0, 3)]
      for n, i in zip(ARTICULACIONES, ids):
        e = estados[i]
        if e is None:
          fila += [""] * 8
          continue
        maximo[i] = max(maximo[i], abs(e["carga"]))
        par = abs(e["carga"]) / 100 * PAR_BLOQUEO * e["volt"] / V_NOMINAL
        fila += [round((objetivo[i] - 2048) / TICKS_POR_GRADO, 2), round((e["pos"] - 2048) / TICKS_POR_GRADO, 2),
                 e["carga"], round(par, 3), round(e["corriente"], 3), e["temp"], e["volt"], e["error"]]
      w_csv.writerow(fila)

      if ciclo - ultimo_dibujo > 0.1:
        ultimo_dibujo = ciclo
        dibujar(ids, objetivo, inicio, estados, maximo, mando, ciclo - t0, ruta_csv, volviendo, lim_servo, avisos)

      time.sleep(max(0.0, dt - (time.time() - ciclo)))
  except KeyboardInterrupt:
    pass
  finally:
    f_csv.close()
    if a.soltar_al_salir:
      for i in ids:
        bus.escribir1(i, ADDR_TORQUE, 0)
    mando.cerrar()
    bus.cerrar()
    print(f"\nRegistro: {ruta_csv}")
    print("Par quitado (pierna suelta)." if a.soltar_al_salir else "La pierna sigue sujeta en su ultima posicion.")


def dibujar(ids, objetivo, inicio, estados, maximo, mando, t, ruta_csv, volviendo, lim_servo, avisos):
  r = ["\033[H", f"PIERNA DERECHA  -  STS3215 7.4 V (bloqueo {PAR_BLOQUEO:.2f} N m)   t={t:6.1f} s   "
       f"mando: {mando.nombre}{'   [volviendo a la pose de arranque]' if volviendo else ''}\033[K", "\033[K",
       f"{'articulacion':12s} {'ID':>3s} {'desde ini':>9s} {'error':>6s} {'carga':>7s} {'par aprox':>9s} "
       f"{'corriente':>9s} {'temp':>5s} {'volt':>5s} {'MAX carga':>9s}  estado\033[K"]
  for n, i in zip(ARTICULACIONES, ids):
    e = estados[i]
    if e is None:
      r.append(f"{n:12s} {i:3d}   SIN RESPUESTA\033[K")
      continue
    par = abs(e["carga"]) / 100 * PAR_BLOQUEO * e["volt"] / V_NOMINAL
    errs = [txt for bit, txt in ERRORES if e["error"] & bit]
    if objetivo[i] in lim_servo[i]:
      errs.append("en el tope de angulo del servo")
    color = "\033[31m" if any(x != "en el tope de angulo del servo" for x in errs) or abs(e["carga"]) > 80 else ("\033[33m" if abs(e["carga"]) > 50 else "")
    r.append(
      f"{color}{n:12s} {i:3d} {(e['pos'] - inicio[i]) / TICKS_POR_GRADO:+8.1f}° "
      f"{(objetivo[i] - e['pos']) / TICKS_POR_GRADO:+5.1f}° {e['carga']:+6.1f}% {par:7.2f}Nm "
      f"{e['corriente']:8.2f}A {e['temp']:4d}C {e['volt']:4.1f}V {maximo[i]:8.1f}%  "
      f"{'ERROR: ' + '+'.join(errs) if errs else 'ok'}\033[0m\033[K"
    )
  r += ["\033[K",
        "carga = % de PWM que usa el servo (100 % = su par de bloqueo). par aprox = carga x 1.91 N m x V/7.4,",
        "valido con la pierna quieta. Amarillo > 50 %, rojo > 80 % o con error de proteccion.\033[K",
        "\033[K",
        "stick izq: cadera (cabeceo / balanceo)  stick der: rodilla  L1-R1: giro cadera  "
        "cruceta: pie arriba/abajo, tobillo izq/der\033[K",
        "triangulo: volver al inicio   circulo: congelar   X: borrar maximos   options: salir\033[K",
        f"registro: {ruta_csv}\033[K"] + [f"\033[33mAVISO: {x}\033[0m\033[K" for x in avisos]
  print("\n".join(r), flush=True)


if __name__ == "__main__":
  main()
