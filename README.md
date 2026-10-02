# Bípedo

Robot bípedo de 12 grados de libertad (6 por pierna) con servos Feetech STS3215, diseñado en
Autodesk Inventor e impreso en PLA. Camina con una política de aprendizaje por refuerzo
entrenada en [mjlab](https://github.com/mujocolab/mjlab) (MuJoCo + GPU) y validada también en
Gazebo Harmonic.

| | |
|---|---|
| Masa | 1.568 kg |
| Altura | ~0.46 m (torso a 0.262 m en la pose de pie) |
| Articulaciones por pierna | cadera cabeceo, balanceo y giro · rodilla · tobillo balanceo y cabeceo |
| Servos | Feetech STS3215 (modelo de simulación: 12 V; pierna real: 7.4 V, 19.5 kg·cm) |
| Control | Raspberry Pi 5 → URT-2 → bus de servos; IMU en el torso |

![Diseño: frente, lado, isométrica y atrás](docs/img/diseno_vistas.png)

## Estado (2026-10-02)

- **Simulación:** la política camina en MuJoCo (sigue el 85–92 % de la velocidad pedida) y en
  Gazebo, sin caerse en ninguno de los dos.
- **Hardware:** pierna derecha ensamblada con 6 servos de 7.4 V y movida con el mando PS5.
  Ver [Pierna derecha real](#pierna-derecha-real).
- **Pendiente:** la política está entrenada con el servo de **12 V**. Antes de subirla al robot
  con servos de 7.4 V hay que identificar ese servo y reentrenar (ver abajo).

El detalle técnico completo (decisiones, mediciones, hipótesis descartadas) está en
[`ESTADO.md`](ESTADO.md).

## Diseño

Las piezas vienen del ensamble de Inventor (`diseno/inventor_export/*.stl`, con
`ocurrencias.json` para las posiciones). `herramientas/modelo/gen_mjcf.py` genera desde ahí el
modelo MuJoCo pieza por pieza: masas medidas (`diseno/masas_medidas.json`), rangos medidos
(`diseno/rangos.json`) y ejes reales de cada servo.

![Mallas visuales y cajas de colisión](docs/img/diseno_colisiones.png)

*Izquierda: mallas. Derecha: cajas de colisión que usa la física (las suelas son la envolvente
de los 4 tacones de TPU).*

El servo se modeló con `herramientas/servo/` a partir de 97 ensayos públicos del STS3215 12 V
(modelo BAM m1): kp = 33.9 N·m/rad, kd = 1.07 N·m·s/rad, armadura 0.029 kg·m², fricción
0.217 N·m y saturación 2.94 N·m a 0 rad/s → 0 a 4.72 rad/s
(`mjlab/src/assets/robots/bipedo/xmls/servo_sts3215_12v.json`).

## Simulación y entrenamiento (MuJoCo / mjlab)

![Caminando en MuJoCo](docs/img/mujoco_caminando.gif)

![Un ciclo de marcha](docs/img/mujoco_secuencia.png)

- Tarea `Bipedo-Flat` (seguimiento de velocidad en piso plano), 4096 entornos en una RTX 4060,
  6000 iteraciones en 2 h 29 min. Política: `politica/policy.onnx` (47 observaciones → 12
  acciones, 50 Hz).
- **El frente del modelo es −x**: "adelante" es `vx` negativo en el marco del modelo.

| Comando | Velocidad real / pedida | \|wz\| medio |
|---|---|---|
| adelante 0.35 m/s | 86.9 % | 0.100 rad/s |
| adelante 0.20 m/s | 90.5 % | – |
| atrás 0.20 m/s | 81.5 % | 0.080 rad/s |
| lateral 0.15 m/s | 63.9 % | – |
| giro 0.8 rad/s | 99.6 % | – |

Los archivos de `mjlab/` se copian sobre un clon de
[unitree_rl_mjlab](https://github.com/unitreerobotics/unitree_rl_mjlab) (ver
`mjlab/LEEME.md`):

```bash
./entrenar_bipedo.sh            # entrenar (4096 entornos)
./ver_bipedo.sh ultimo          # ver la política
python jugar_mando.py ultimo    # pilotarla con el mando PS5
python medir_politica.py ultimo # medir velocidad real vs pedida
```

## Gazebo (sim2sim)

![Caminando en Gazebo](docs/img/gazebo.png)

`gazebo/` corre la misma `policy.onnx` dentro de Gazebo Harmonic con un plugin de gz-sim en
C++. El modelo SDF se genera desde el MJCF (`gen_sdf.py`).

- La armadura del servo es imprescindible: sin ella la política se cae hasta en MuJoCo. SDF no
  la tiene, así que se modela con un rotor por articulación acoplado con `mimic` (reductora
  1:100), lo que obliga a usar el motor **bullet-featherstone**.
- Camina sin caerse en todos los comandos, pero sigue peor que en MuJoCo (adelante 0.35: 49 %
  frente a 88 %). Ya están descartados como causa el paso de 1 ms, la fricción suavizada y el
  deslizamiento de los pies. Detalle en [`gazebo/LEEME.md`](gazebo/LEEME.md).

```bash
cd gazebo && ./simular.sh       # el panel "Teleop" manda /bipedo/cmd_vel (x adelante)
./medir_gz.py                   # medición, en otra terminal
```

## Pierna derecha real

`pierna_derecha/pierna_mando.py` mueve los 6 servos con el mando PS5 y muestra en vivo, por
servo, el ángulo, la carga (% del par de bloqueo), el par aproximado, la corriente, la
temperatura y el voltaje. Cada sesión se guarda en `pierna_derecha/registros/*.csv`.

![Carga de cada servo en las pruebas](docs/img/pierna_carga.png)

En las 4 sesiones del 2026-10-02 (≈ 13 min en total), **ningún servo pasó del 38 % de su par de
bloqueo** (cadera balanceo: 38 %; el resto ≤ 37 %). Coincide con el modelo: mover la pierna en
el aire pide como mucho ~0.39 N·m (20 % de 1.91 N·m).

Lo que también muestran los registros:

- **Alimentación medida por los servos: 11.0–12.3 V**, por encima de lo nominal para la
  versión de 7.4 V. Pendiente de confirmar qué fuente se usó y qué versión de servo es.
- Temperatura de hasta 60 °C en lecturas normales, más 27 lecturas sueltas de 61–150 °C que
  aparecen y desaparecen en décimas de segundo (probablemente lecturas corruptas del bus).
- Un único error de protección (voltaje, servo 6) en la última fila de la última sesión, cuando
  los 6 servos caen a ~4 V a la vez: es el corte de la alimentación al terminar.

**Ojo, para caminar no alcanza con eso:** en simulación, al caminar a 0.35 m/s la cadera, la
rodilla y el tobillo piden picos de 2.3–2.4 N·m, por encima de los 1.91 N·m del servo de
7.4 V (el 7 % del tiempo).

Configuración de los servos (EEPROM): IDs 1–6 = cadera cabeceo, cadera balanceo, cadera giro,
rodilla, tobillo balanceo, tobillo cabeceo. El servo 6 tiene su tope superior en +80° (subido
desde +27.2° el 2026-10-02) y su límite de par al 50 %.

```bash
cd pierna_derecha
python pierna_mando.py --escanear
python pierna_mando.py --ids 1,2,3,4,5,6
```

| Control | Qué mueve |
|---|---|
| Stick izquierdo | cadera cabeceo (arriba/abajo) y balanceo (izq./der.) |
| Stick derecho arriba/abajo | rodilla |
| Cruceta arriba/abajo | tobillo cabeceo (el pie) |
| Cruceta izq./der. | tobillo balanceo |
| L1 / R1 | cadera giro |
| Triángulo / Círculo / X / Options | volver al inicio / congelar / borrar máximos / salir |

## Estructura

| Carpeta | Contenido |
|---|---|
| `diseno/` | STL exportados de Inventor, posiciones, masas y rangos medidos |
| `herramientas/modelo/` | Generador del MJCF y utilidades (cinemática, cero, test del pie, render) |
| `herramientas/servo/` | Identificación y validación del servo STS3215 |
| `mjlab/` | Robot y tarea para unitree_rl_mjlab, scripts de entrenamiento, visor y mando |
| `politica/` | `policy.onnx` entrenada y la configuración con la que se entrenó |
| `gazebo/` | Modelo SDF, mundo, plugin y scripts del sim2sim |
| `pierna_derecha/` | Control de la pierna real con el mando y registros de las pruebas |
| `docs/` | Imágenes y el script que las genera (`generar_capturas.py`) |

## Entorno

Ubuntu 24.04, RTX 4060 Laptop, conda env `unitree_rl_mjlab` (Python 3.11, mjlab 1.2.0,
MuJoCo 3.5.0), ROS 2 Jazzy con su Gazebo Harmonic (gz-sim 8.11). Los scripts asumen
`~/unitree_rl_mjlab` como clon de unitree_rl_mjlab con estos archivos encima.
