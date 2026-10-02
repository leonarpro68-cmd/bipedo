# Bípedo en MuJoCo: entrenar la caminata con unitree_rl_mjlab

Esta carpeta agrega el bípedo como un robot más de
[unitree_rl_mjlab](https://github.com/unitreerobotics/unitree_rl_mjlab) y crea la tarea
**`Bipedo-Flat`**: seguir una velocidad (adelante/atrás, lateral y giro) sobre piso plano.

## 1. Instalar (una sola vez)

Necesitas Ubuntu 22.04 o 24.04, una GPU NVIDIA con driver 550 o más nuevo y conda.

```bash
conda create -n unitree_rl_mjlab python=3.11 -y
conda activate unitree_rl_mjlab
sudo apt install -y libyaml-cpp-dev libboost-all-dev libeigen3-dev libspdlog-dev libfmt-dev
bash instalar.sh                  # clona el repo en ~/unitree_rl_mjlab y copia el bípedo
```

`instalar.sh` fija `mujoco==3.5.0` y `warp-lang==1.12.0`. Sin eso, `pip` baja versiones
nuevas con las que mjlab 1.2.0 no arranca (`AttributeError: mjENBL_MULTICCD`).

## 2. Ver el modelo antes de entrenar

```bash
cd ~/unitree_rl_mjlab
python -m mujoco.viewer --mjcf=src/assets/robots/bipedo/xmls/scene_bipedo.xml
```

En el visor, la tecla 3 muestra las cajas de colisión y Shift+5 los sitios (IMU y pies).

## 3. Entrenar

```bash
python scripts/train.py Bipedo-Flat --env.scene.num-envs=4096
tensorboard --logdir logs/rsl_rl/bipedo_velocity    # en otra terminal
```

- Si la GPU tiene poca memoria (8 GB o menos), usa `--env.scene.num-envs=2048`.
- Cada 100 iteraciones se guarda `model_N.pt` y `policy.onnx` en
  `logs/rsl_rl/bipedo_velocity/<fecha>/`.
- Qué mirar en tensorboard: `Episode_Termination/fell_over` tiene que bajar hacia 0 y
  `Episode_Reward/track_linear_velocity` tiene que subir. Si a las 1500 iteraciones sigue
  cayéndose, avísame con las curvas.
- A las ~2000 iteraciones el comando de velocidad pasa del rango fácil al completo.

## 4. Ver la política entrenada

```bash
python scripts/play.py Bipedo-Flat --checkpoint_file=logs/rsl_rl/bipedo_velocity/<fecha>/model_<N>.pt
```

Si el visor nativo no abre, agrega `--viewer viser`: se abre en el navegador.

## 5. Qué tiene el modelo (`bipedo.xml`)

Sale directo del ensamble `Torso_v2/Robot_v2.iam`: se exportaron las 103 piezas con su
posición real y un script arma los cuerpos. No hay cotas escritas a mano.

| Parte | Cómo se modeló |
|---|---|
| Marco | x adelante (lado del tobillo 1), y izquierda, z arriba. El origen del torso está en el punto medio del eje de cabeceo de cadera. |
| Pierna izquierda | Es la que en Inventor lleva el sufijo `_der` (x > 0 en Inventor). |
| Cero articular | Pierna recta y suela horizontal: todos los ejes de servo quedan alineados. El ensamble de Inventor estaba a cadera −7.6° / 0.7° / 3.2° de ese cero, y el resto ya estaba en cero. |
| Ejes | Salen de cada STS3215 (eje de salida en x = 12.5 mm del servo) y quedan exactamente en x, y o z. El residuo es menor de 0.0001°. |
| Cadena | cadera cabeceo → cadera balanceo → cadera giro → rodilla → tobillo balanceo → tobillo cabeceo. La cadera 3 va al revés (cuerpo en el muslo, disco en el Joint) y así se modeló. |
| Masas | Pieza impresa = cáscara de 0.85 mm (2 perímetros) + 10 % de relleno, PLA 1.24 g/cm³. Tacones TPU macizos. Servo 55 g (50 cuerpo + 5 disco). Electrónica: batería 350 g, Pi 5 + ventilador 62 g, convertidor 35 g, URT-2 20 g, IMU 3 g. **Total 1.57 kg.** |
| Inercias | Se calculan pieza por pieza sobre la malla real, con esa distribución de masa. |
| Colisión con el piso | La suela de cada pie es una caja que envuelve los 4 tacones de TPU (4 contactos por pie). |
| Autocolisión | Cajas en muslo, pantorrilla, unión de tobillo y pie. Una pierna choca con la otra y con el piso, nunca consigo misma. |
| Sensores | `imu` en el alojamiento real del IMU, a 40.6 mm sobre el eje de cadera: giroscopio, velocímetro, acelerómetro y cuaternión. También sitios `left_foot` y `right_foot` bajo la suela. |
| Rangos | Salen de los barridos de interferencia en Inventor, con 3° de margen (tabla abajo). |

| Articulación | Rango (grados) | Signo + |
|---|---|---|
| hip_pitch | −75 … +50 | muslo hacia atrás |
| hip_roll | izq −28 … +38, der −38 … +28 | pierna hacia la izquierda del robot |
| hip_yaw | −38 … +38 (las cabezas allen del muslo topan a 41°) | antihorario visto desde arriba |
| knee | −5 … +100 | flexión (pie hacia atrás) |
| ankle_roll | −30 … +30 | pie hacia la izquierda |
| ankle_pitch | −55 … +55 | punta hacia abajo |

Pose inicial de entrenamiento: cadera −0.30 rad, rodilla +0.60 rad, tobillo −0.30 rad, con
el torso a 0.262 m.

## 6. El servo (lo más importante para que funcione en el robot real)

El STS3215 no es un motor ideal. Es un control P interno con saturación de voltaje,
fricción grande y la inercia del motor amplificada por la reducción de 1:345. Para
modelarlo se ajustó el modelo **BAM m1** (Rhoban, ICRA 2025) con **97 ensayos reales de un
STS3215 de 12 V**, publicados en `T-K-233/bam`. El ajuste se validó con los ensayos de
P = 8, que no se usaron para ajustar.

| Parámetro | Valor | En mjlab |
|---|---|---|
| kp equivalente (firmware P = 32) | 33.9 N·m/rad | `stiffness` |
| kd (fuerza contraelectromotriz) | 1.07 N·m·s/rad | `damping` |
| Armadura (rotor reflejado) | 0.0293 kg·m² | `armature` |
| Fricción de Coulomb | 0.217 N·m | `frictionloss` |
| Fricción viscosa | 0.031 N·m·s/rad | `damping` de la articulación |
| Par máximo / velocidad en vacío | 2.94 N·m / 4.72 rad/s (hoja de datos) | `DcMotorActuatorCfg` (recta par-velocidad) |
| Retardo del bus | 0 a 10 ms | `DelayedActuatorCfg` |

- Error del modelo en MuJoCo contra los ensayos: **26 mrad (1.5°) en validación** y 29 mrad
  en ajuste.
- El par máximo real no aparece en los ensayos (el péndulo nunca pasa de ~1 N·m). Por eso se
  usa el de la hoja de datos, que es conservador; el BAM extrapola 5.3 N·m. Entrenar con
  menos par del que hay es lo seguro.
- **En el robot real, deja el `P_Coefficient` de los servos en 32**, que es el valor de
  fábrica. Si lo cambias, el kp de la simulación deja de coincidir.

## 7. Aleatorización (para que la política aguante las diferencias con el robot real)

| Qué | Rango |
|---|---|
| Fricción de la suela | 0.4 – 1.3 |
| Masa del torso y de cada eslabón | ±10 % |
| Centro de masa del torso | ±15 mm en x, ±10 mm en y, ±15 mm en z |
| kp y kd del servo | ±20 % |
| Fricción del servo | ±40 % |
| Armadura del servo | ±20 % |
| Error de calibración del cero | ±1.1° |
| Retardo | 0 – 10 ms |
| Empujones | cada 5–6 s, hasta 0.25 m/s |
| Ruido del IMU y de los encoders | valores del repo de Unitree |

Comandos: adelante −0.2 … 0.35 m/s, lateral ±0.15 m/s, giro ±0.8 rad/s. Paso de 0.5 s.
Altura de pie en vuelo: 3.5 cm.

## 8. Lo que tienes que medir para afinar el modelo

1. **Pesa las piezas** y anota los gramos en `herramientas/modelo/masas_medidas.json`,
   reemplazando los `null`. Lo que más importa es la batería (supuse 350 g), la Pi, el pie
   y un servo. Después regenera el modelo:
   ```bash
   cd herramientas/modelo
   python gen_mjcf.py ~/unitree_rl_mjlab/src/assets/robots/bipedo/xmls
   ```
   El script conserva la forma de cada pieza y escala su masa e inercia al valor medido.
2. **IMU:** en la simulación, sus ejes son los del torso (x adelante, y izquierda, z
   arriba). Si lo montas girado, hay que rotar sus lecturas en el robot.
3. **Cero de los servos:** con la pierna recta y la suela plana, ese es el cero de todas
   las articulaciones. Lo vas a necesitar para pasar la política al robot.

## 9. Archivos

```
bipedo_mjlab/
├── instalar.sh
├── overlay/src/…                    se copia encima de unitree_rl_mjlab
│   ├── assets/robots/bipedo/
│   │   ├── bipedo_constants.py      servo, colisiones, pose inicial
│   │   └── xmls/                    bipedo.xml, scene_bipedo.xml, mallas, servo_sts3215_12v.json,
│   │                                reporte_modelo.json (masas, residuos de ejes)
│   └── tasks/velocity/config/bipedo/ env_cfgs.py (tarea), rl_cfg.py (PPO), __init__.py
└── herramientas/
    ├── modelo/                      regenera el MJCF desde el export de Inventor
    │   ├── gen_mjcf.py              python gen_mjcf.py <carpeta xmls>
    │   ├── masas_medidas.json       tus pesadas
    │   ├── rangos.json              rangos articulares
    │   ├── test_pie.py              prueba de pie en MuJoCo (CPU)
    │   └── inventor_export/         103 piezas exportadas del ensamble
    └── servo/                       ajuste BAM y validación del STS3215 12 V
```

Probado en la nube (CPU) con el commit `1425b15` de unitree_rl_mjlab, mjlab 1.2.0,
mujoco 3.5.0 y mujoco-warp 3.5.0. Se probó la instalación limpia, la lista de tareas, la
creación del entorno, 3 iteraciones de PPO con exportación a ONNX y que el robot se sostiene
de pie en la pose inicial. **No se entrenó hasta caminar**: eso necesita tu GPU.
