# Bípedo en Gazebo (sim2sim)

Corre la política entrenada en mjlab (`policy.onnx`, corrida `2026-09-29_09-59-41`) dentro de
Gazebo Harmonic, en lazo cerrado y sin ROS de por medio.

```bash
cd ~/bipedo/bipedo_gazebo
./simular.sh               # con interfaz; el panel "Teleop" de la derecha manda el comando
./simular.sh -s            # sin interfaz
./medir_gz.py              # en otra terminal: mide velocidad real vs pedida (como medir_politica.py)
gz topic -t /bipedo/cmd_vel -m gz.msgs.Twist -p 'linear: {x: 0.25}'   # comando a mano
```

**Comando** (`/bipedo/cmd_vel`, `gz.msgs.Twist`) en la convención de ROS **respecto al robot**:
`linear.x` = adelante, `linear.y` = izquierda, `angular.z` = giro. El plugin lo convierte al
frente −x del modelo y lo recorta a lo entrenado (adelante ≤ 0.35, atrás ≤ 0.2, lateral ≤ 0.15
m/s, giro ≤ 0.8 rad/s).
**Estado** (`/bipedo/estado`, `gz.msgs.Float_V`) = `[v_adelante, v_izquierda, wz, z_torso, caído]`.

## Archivos

| Archivo | Qué es |
|---|---|
| `gen_sdf.py` | `bipedo.xml` → `modelo/bipedo/model.sdf` + `mundo/bipedo.sdf`. Regenerar si cambia el MJCF, el servo o la política (env conda) |
| `plugin/BipedoPolicy.cc` | Sistema de gz-sim: observaciones, ONNX a 50 Hz, servo DC en cada paso de 1 ms |
| `referencia_mujoco.py` | El mismo lazo en MuJoCo puro, sin mjlab, para comparar (env conda) |
| `medir_gz.py` | Medición en Gazebo (Python del sistema: `/usr/bin/python3`) |
| `mundo/gui.xml` | Paneles de la GUI que se incrustan en el mundo |

## Decisiones de modelado

- **Armadura del servo.** SDF no tiene armadura, y la del STS3215 (0.029 kg·m²) es ~100 veces
  la inercia de los eslabones. **Sin ella la política se cae en todo**, incluso en MuJoCo con
  paso de 0.2 ms (`referencia_mujoco.py --sin-armadura`), así que la dependencia es física, no
  numérica. Se modela como en el servo real: un rotor por articulación, en el eslabón padre,
  acoplado con `mimic` a N=100 vueltas por vuelta y con inercia `armadura/N²`. En el espacio
  articular suma exactamente la armadura; al cuerpo entero, nada apreciable.
- **Motor de física: bullet-featherstone.** Es el único de Harmonic que implementa `mimic`
  (dartsim no). El plugin avisa en el log si los rotores no siguen a la articulación.
- **Servo** igual que el `DcMotorActuator` de mjlab: PD (kp 33.9, kd 1.07) saturado por la
  recta par-velocidad (2.94 N·m a 0, 0 a 4.72 rad/s), más amortiguamiento 0.0305 y fricción
  0.217 N·m (suavizada con `tanh(qd/0.02)`; en MuJoCo es una restricción). Valores leídos de
  `servo_sts3215_12v.json`, no copiados a mano.
- **Retardo del bus**: fijo en 5 ms (el entrenamiento sortea 0–10 ms).
- **Colisiones**: sin choque entre piernas (Gazebo no permite las máscaras por pierna de
  MuJoCo); las piernas sin fricción salvo las suelas (condim 1 en el MJCF).
- **Observaciones** sin ruido, de la pose y velocidades exactas del torso (como `play` en mjlab).

## Resultado (2026-10-02, `policy.onnx` de 6000 it.)

Comando fijo, 2 s de arranque + 8 s de medida, desde la pose home. "Sigue" = velocidad real /
pedida.

| Comando | mjlab (`model_6000`) | MuJoCo puro, 1 ms | **Gazebo** |
|---|---|---|---|
| adelante 0.35 | 86.9 % | 88.1 % | **49.2 %** (\|wz\| 0.138) |
| adelante 0.20 | 90.5 % | 92.5 % | **67.0 %** |
| atrás 0.20 | 81.5 % | 86.0 % | **56.1 %** |
| lateral 0.15 | 63.9 % | 67.3 %* | **61.6 %** |
| giro 0.80 | 99.6 % | 100.6 %* | **61.9 %** |
| quieto | – | estable | estable, z = 0.265 |

\* con paso de 5 ms. **Cero caídas en Gazebo.**

Descartado como causa de la brecha (medido): el paso de 1 ms y la fricción `tanh` (MuJoCo con
ambos sigue en 88 %), y que resbalen los pies (Gazebo con el doble de fricción en el piso da el
mismo 49.2 %). Queda: contacto de bullet frente al contacto blando de MuJoCo, y la respuesta
articular a través del rotor `mimic`. Próximo paso si interesa: comparar la respuesta a escalón
de una articulación en los dos simuladores.
