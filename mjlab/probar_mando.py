"""Comprueba que el mando se lee bien. Mueve los sticks y mira los numeros.

Uso:  python probar_mando.py  [segundos]
Ctrl+C para salir.
"""

import sys
import time

from mando_ps5 import MandoPS5, escalar

# Rangos con los que se entreno la politica (de env_cfgs.py).
RANGOS = {"x": (-0.2, 0.35), "y": (-0.15, 0.15), "yaw": (-0.8, 0.8)}


def main() -> int:
  limite = float(sys.argv[1]) if len(sys.argv) > 1 else 0.0
  try:
    m = MandoPS5()
  except RuntimeError as e:
    print(e)
    return 1

  print(f"Mando: {m.nombre}  ({m.ruta})")
  print("Mueve los sticks. Ctrl+C para salir.\n")
  print(f"{'avance':>8} {'lateral':>8} {'giro':>8}   ->  {'vx m/s':>8} {'vy m/s':>8} {'wz rad/s':>9}  alto")
  t0 = time.time()
  try:
    while True:
      if limite and time.time() - t0 > limite:
        break
      a, l, g = m.avance, m.lateral, m.giro
      vx = escalar(a, *RANGOS["x"])
      vy = escalar(l, *RANGOS["y"])
      wz = escalar(g, *RANGOS["yaw"])
      print(f"{a:8.3f} {l:8.3f} {g:8.3f}   ->  {vx:8.3f} {vy:8.3f} {wz:9.3f}   {'SI' if m.alto else '  '}", end="\r", flush=True)
      time.sleep(0.05)
  except KeyboardInterrupt:
    pass
  finally:
    m.cerrar()
    print("\nlisto")
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
