# Estado del bípedo — para continuar

**Última actualización:** 2026-11-30 noche (ya levanta el pie; gira por retraso de servos; ver sección 000000)
**Máquina:** Ubuntu 24.04.4 · RTX 4060 Laptop (8 GiB) · driver 595.71.05 / CUDA 13.2

---

## 000000. ACTUALIZACIÓN 2026-11-30 (noche): ya levanta el pie — ahora se tuerce por el retraso de los servos

**Dónde quedamos:** la política nueva levanta el pie en el robot real, pero el torso gira
(yaw ~1.2 rad/s caminando) y se tambalea. Causa encontrada: **los servos reales responden más
lento que el modelo de la simulación**. **Siguiente paso (2026-12-01):** decidir con Leo y lanzar
el reentreno con retraso aleatorio en los servos (ver "Próximo paso").

### Reentrenos para levantar el pie (aprobados por Leo)
| Corrida | Cambio | Resultado |
|---|---|---|
| 18-34-32 | `foot_clearance` −3, `foot_slip` −1 | parada ~2350 it.: no subió el pie (esa recompensa se esquiva moviendo el pie lento) |
| 19-48-10 | + `foot_swing_height` −1 (altura máxima de cada paso, objetivo 35 mm) | parada ~1200 it.: se estancó en ~13 mm |
| **20-21-01** | `foot_swing_height` **−5** | **6000 it., 0 caídas. Es la que está en la Pi.** |

- `env_cfgs.py` actual (sin commit; copia sincronizada en `repo/mjlab/...`): `foot_clearance` −3,
  `foot_slip` −1, `foot_swing_height` −5. Backup: `env_cfgs.py.bak_pre_levante_pie`.
- Candidatas en `politica/candidatas/` (sin commit): `policy_swing1_model1200`,
  `policy_swing5_model1500`, **`policy_swing5_model6000`** (elegida).
- model_6000 medida en MuJoCo con el controlador de a bordo (`pruebas_sim/levante.py`):

  | Velocidad | Levante izq/der | Sigue la velocidad | yaw rms |
  |---|---|---|---|
  | 0.12 m/s | 17.8 / 17.2 mm | 88 % | 0.05 |
  | 0.20 m/s | 19.5 / 17.2 mm | 92 % | 0.09 |
  | 0.35 m/s | 23.4 / 19.1 mm | 91 % | 0.20 |

  (La del 29 levantaba 6-8 mm a 0.12 m/s.) `medir_rangos.py`: 0 % fuera de topes; la más justa
  es la cadera izquierda roll (+0.126 de un tope de +0.141).
- En la Pi: `~/chaskibot/politica/policy.onnx` = model_6000 (md5 8e2b40…).
  La del 29 quedó en `~/chaskibot/politica/policy_20261129_backup.onnx` (para volver: copiarla
  encima de `policy.onnx`).

### Pruebas en el suelo con la nueva (registros `marcha_20261130_230609`, `_232112`; video
`~/bipedo/WhatsApp Video 2026-11-30 at 11.08.58 PM.mp4`)
- **Levanta el pie** claramente (rodilla doblada, pie en el aire). Las 12 articulaciones cumplen
  92-105 % de la amplitud pedida (la pierna que ayer se quedaba corta ahora llega).
- **Gira sobre sí mismo**: yaw 1.17-1.23 rad/s rms caminando adelante, 0.6-0.8 con comando 0
  (en sim 0.05). Se tambalea hasta 28-42° y da pasos de recuperación aunque el comando sea 0.
  En el video da casi media vuelta en ~10 s. En madera los cables colgaban entre las piernas.
- Programa sin fallos: 0 atrasos, ciclo ≤ 5.4 ms, 12 V estable. La temperatura volvió a marcar
  70 °C una vez (falla de lectura conocida, sin arreglar).

### Diagnóstico del giro (MuJoCo, scripts en `robot_real/a_bordo/pruebas_sim/`)
- **Fricción del pie: NO es la causa** (`giro.py`). De 0.9 a 0.2 el yaw en sim queda en 0.05-0.08.
- **Signo del gyro z: NO es la causa** (`giro2.py`, invertido → 0.09 rad/s).
- **Retraso de los servos: SÍ** (`giro2.py`). Retraso extra en las órdenes → yaw rms:
  5 ms 0.05 · 20 ms 0.17 · **40 ms 0.98 (como el real)** · 60 ms se cae.
- Medido en los registros reales (correlación cruzada objetivo → posición medida, tramo de 15 s
  más activo; `retraso_sim.py` hace lo mismo en sim):
  - sim (modelo actual): 55-70 ms
  - **IDs 1-6: 90-155 ms** (30-90 ms más lentos que el modelo)
  - **IDs 7-12: 170-330 ms** (100-260 ms más lentos), y además los siguen peor: rodilla,
    tobillo y cadera roll de esa pierna (pierna derecha según `mapa_articulaciones.json`).
  - Igual en las pruebas de ayer y de hoy. **No es el P**: los 12 tienen P_Coefficient = 32.
    Sospechas para la pierna de los IDs 7-12: carga, roce mecánico o alimentación.

### Próximo paso (pendiente de aprobación de Leo)
1. **Recomendado:** reentrenar con **retraso aleatorio de 0-80 ms** en las órdenes a los servos
   (evento de aleatorización en `env_cfgs.py`; no toca la física del modelo). ~2.5 h. Luego medir
   con `pruebas_sim/giro2.py` (debe aguantar 40-60 ms sin girar) y `levante.py`.
2. Alternativa más larga: volver a identificar el modelo del servo con carga
   (`servo_sts3215_12v.json`) para que la sim sea tan lenta como el real.
3. Leo: revisar a mano la pierna de los IDs 7-12 (roces, tornillos, cables de alimentación);
   asegurar el cable USB de la placa; probar en goma/EVA con los cables subidos y el arnés flojo.
4. Commit pendiente (cuando Leo lo pida): `env_cfgs.py` con `foot_swing_height`,
   `politica/candidatas/`, `robot_real/a_bordo/pruebas_sim/` y este ESTADO.md.

### Cómo se lanza todo (recordatorio)
- Programa del robot por ssh: `ssh pituca 'cd ~/chaskibot/robot_real/a_bordo && ../../venv/bin/python -u chaskibot.py'`
  (mando: X pose, R1 caminar, Triángulo pose, O paro, PS salir; registros en `registros/`).
- Pruebas en sim: desde `robot_real/a_bordo`, con `~/miniconda3/envs/unitree_rl_mjlab/bin/python pruebas_sim/<script>.py <policy.onnx>`
  (`retraso_sim.py` necesita además la carpeta de `giro2.py` como 2.º argumento).

---

## 00000. ACTUALIZACIÓN 2026-11-30: primera prueba en el suelo — arrastra los pies

**Dónde quedamos:** reentrenando para que la política levante más el pie
(`logs/rsl_rl/bipedo_velocity/2026-11-30_18-34-32`, termina ~21:05). Falta medirla en sim
(levante del pie, seguimiento, topes) y, si mejora, copiarla a `politica/` y a la Pi.

### Rearme del robot
- Leo desarmó el robot para ajustar piezas sueltas. Con la pierna izquierda recta, ID 8 leía 1746
  e ID 9 2768 (EEPROM intacta: se habían movido los acoples). Se recalibró el centro de los dos
  (`calibrar_centro_st3215.py`, copias en `robot_real/backups_servos/servo_id{8,9}_*_20261130_*`).
- Comprobado colgado con `--solo-pose`: error ≤ 0.3° en las 12. En el banco, marcha igual o mejor
  que el 29 (error 0.5-2.2°; ID 11 bajó de 5.3° a 3.0°).
- **Lección:** después de cualquier desarme, `--probar-bus` con las piernas rectas antes de pulsar X.

### Prueba en el suelo (con arnés; registros `marcha_20261130_1750*`, `_1817*`, `_1819*`)
- No se cae ni salta ninguna parada, pero **arrastra los pies** y se tuerce (yaw 0.9-1.2 rad/s rms
  contra 0.06 en sim). En goma pasa lo mismo, así que no es solo el porcelanato.
- Causa principal: la política del 29 levanta muy poco el pie **incluso en sim** (6-8 mm a
  0.12 m/s, 12-19 mm a 0.35 m/s; la recompensa apunta a 35 mm).
- Pierna izquierda: rodilla (ID 10) y tobillo roll (ID 11) cumplen el 67 % y el 52 % de lo pedido
  con carga. A mano se sienten iguales y su EEPROM es idéntica a la de los IDs 4 y 5; esa pierna
  carga más porque el robot se ladea ~1.8° a su izquierda.
- **IMU montada 1.1° torcida** (alabeo). Corregido: `imu_gravedad_nivelada` en `config_pi.json`
  + `matriz_montaje()` en `imu_bmi088.py`. Verificado con `probar_en_mujoco.py --montaje ... --corregir`.
- La placa de servos se desconectó sola dos veces: asegurar el cable USB.

### Reentrenamiento (aprobado por Leo)
- `env_cfgs.py`: `foot_clearance` −1.0 → **−3.0**, `foot_slip` −0.25 → **−1.0**. Nada más.
  Backup en `~/unitree_rl_mjlab/.../env_cfgs.py.bak_pre_levante_pie`.

---

## 0000. ACTUALIZACIÓN 2026-11-29: política definitiva + Raspberry Pi funcionando

**Dónde quedamos:** listo para la **primera prueba en el suelo con soporte**. Todo lo
anterior funciona con el robot colgado y con el mando.

### Política definitiva (entrenada con los topes reales)

- `bipedo.xml`: cada articulación limitada a la intersección modelo ∩ topes reales de
  `mapa_articulaciones.json` (aprobado por Leo). Antes, `model_6000` de septiembre metía la
  cadera roll hacia adentro hasta 0.18 rad, y el tope real es 0.141.
  Backup del XML: `~/unitree_rl_mjlab/.../xmls/bipedo.xml.bak_pre_topes_reales`.
- Corrida `logs/rsl_rl/bipedo_velocity/2026-11-29_00-34-06`, 6000 it., 2 h 36 min.
  `politica/policy.onnx` es esta corrida.
- Medida con `medir_politica.py` y `medir_rangos.py` (64 entornos, 0 caídas, 0 % fuera de topes):

  | Comando | Septiembre | **Nueva** |
  |---|---|---|
  | adelante 0.35 | 86.9 % | **88.7 %** |
  | adelante 0.20 | 90.5 % | **94.1 %** |
  | atrás 0.20 | 81.5 % | **84.4 %** |
  | lateral 0.15 | 63.9 % | **76.7 %** |
  | giro 0.8 | 99.6 % | **102.6 %** |

### Programa a bordo: `robot_real/a_bordo/` (ver su `LEEME.md`)

- La Pi es **`pituca`** (la del Armcar, Ubuntu 24.04, `ssh pituca`, con llave). Programa en
  `~/chaskibot` con su propio venv (`--without-pip --system-site-packages`, porque falta
  `python3-venv` y no se usó sudo). Armcar no se tocó.
- `chaskibot.py`: IMU + 12 servos + política a 50 Hz. Estados APAGADO → POSE → CAMINAR.
  Paradas automáticas: inclinación > 45°, error o servo mudo, IMU congelada, batería baja,
  mando desconectado, Ctrl+C, SIGTERM o SIGHUP.
- Validado en el PC con `probar_en_mujoco.py` (el mismo controlador contra MuJoCo, con pasos
  enteros, signos, topes e IMU girada): camina igual que en mjlab.
- Hardware: placa de servos en `/dev/ttyACM0` (el primer cable USB era solo de carga).
  SYNC_READ OK, 4 ms para los 12. IMU en I2C 0x19/0x69, 400 Hz.

### Calibraciones hechas en el robot

- **IMU:** `ejes_imu = {"x": "-y", "y": "+x", "z": "+z"}` (chip con z arriba y +y hacia adelante).
- **Mando** (por cable, `calibrar_mando.py`): ABS_Y, ABS_X y ABS_RX, todos con signo −1. En la
  Pi, arriba = mínimo, al revés que en el PC. Usuario `leonar` añadido al grupo `input`.
- **Servos (EEPROM, con permiso de Leo; copias en `robot_real/backups_servos/`):**
  - IDs 1-6: P_Coefficient **16 → 32**, igual que los 7-12 y el modelo. Venían configurados
    como un brazo LeRobot. El resto de la configuración es idéntica entre los dos grupos.
  - ID 8 (cadera roll izq.): centro recalibrado. Con la pierna recta leía 1962, así que el cero
    estaba 7.6° hacia adentro y se veía la pierna ladeada. Ahora marca 2048.
  - Las dos cosas persisten tras reiniciar la fuente.

### Pruebas con el robot colgado (registros en `robot_real/a_bordo/registros/`, fuera de git)

- Pose inicial: error ≤ 0.3° en las 12 articulaciones. Leo confirmó a la vista que la pose es correcta.
- Marcha con la política nueva y el mando, 33 s: comandos al 50 % en todo su rango, ciclo
  máx. 21 ms, error de seguimiento 1-3°, sin recortes. El botón O para al instante.
- **A vigilar:** el tobillo roll izquierdo (ID 11, `right_ankle_roll`) tiene el mayor error en
  las tres pruebas (5-7° frente a 1-3°). Si se repite en el suelo, revisar a mano si tiene juego
  o roce.
- Colgado, el torso marca ~3.7° de inclinación. Hay que comprobar de pie si es la postura al
  colgar o si la IMU está montada torcida. Si es la IMU, añadir una corrección de montaje.

### Siguiente sesión

1. **Suelo con soporte** (arnés o cuerda floja que no cargue peso). En la Pi:
   `cd ~/chaskibot/robot_real/a_bordo && ../../venv/bin/python chaskibot.py`
   - X (pose) → R1 sin tocar sticks (debe quedarse de pie) → cruceta abajo (25 %) → avanzar
     poco a poco. O ante cualquier caída.
2. Revisar la inclinación de la IMU con el robot de pie.
3. Analizar los registros (`analizar_registro.py`) frente a la simulación.
4. Pendiente de software: la prioridad de tiempo real (SCHED_FIFO) necesita root. Hasta ahora
   no hubo atrasos.

---

## 000. ACTUALIZACIÓN 2026-11-28: robot real (servos, mapeo y signos)

Hecho en Windows con el bus de servos real; todo está en **`robot_real/`** (scripts,
`mapa_articulaciones.json`, `NOTAS_servos_ST3215.md`). Meta: robot caminando en la feria
del **2026-12-10**.

**Hardware:** 12 STS3215 de 12 V en un bus (URT-2 por USB, 1 Mbps). IDs 1-6 pierna DERECHA,
7-12 IZQUIERDA, de cadera a pie: hip_pitch, hip_roll, hip_yaw, knee, ankle_roll, ankle_pitch.
Todos calibrados: **2048 = postura erguida** (= pose cero del modelo). IMU: YBX-BMI088 por I2C.

**Servo HS:** uno de los 12 es la versión HS (más rápida, menos par). Estaba en el tobillo
pitch derecho; se cambió de sitio con el de la cadera yaw derecha. Ahora **HS = ID 3**
(cadera yaw der., casi sin carga) y el ID 6 es estándar. **No hace falta modelarlo ni reentrenar.**
El ID 3 tiene límite de par 500; los demás, 1000.

**Mapeo modelo ↔ IDs (corregido y medido).** Referencia: `mjlab/.../xmls/bipedo.xml` de este
repo (frente = −x). El `bipedo.xml` de `bipedo_mjlab_color.zip` está desactualizado (ejes de
rodilla, tobillo y roll invertidos): no usarlo.

- IDs 1-6 (pierna derecha) = `left_*_joint`; IDs 7-12 (izquierda) = `right_*_joint`.
- `rad_modelo = signo * (pasos - 2048) * 2*pi/4096`, con el `signo` de `mapa_articulaciones.json`:

| | hip_pitch | hip_roll | hip_yaw | knee | ankle_roll | ankle_pitch |
|---|---|---|---|---|---|---|
| der. (IDs 1-6) | −1 | −1 | +1 | −1 | −1 | −1 |
| izq. (IDs 7-12) | +1 | −1 | +1 | +1 | −1 | +1 |

  Coherente: pitch/rodilla opuestos entre piernas, roll/yaw iguales. Pose inicial de la
  política en pasos (der | izq): cadera 1852 | 2244, rodilla 1657 | 2439, tobillo 2244 | 1852.
- Topes de las rodillas cerrados en el lado equivocado: ID 4 = 1027-2125, ID 10 = 1971-3069.

**Rango físico vs modelo (topes en EEPROM):**

| Articulación | Modelo | Robot | Riesgo |
|---|---|---|---|
| **hip_roll hacia dentro** | 0.66 rad (38°) | **~0.14 rad (8°)** | **ALTO** |
| hip_pitch hacia atrás | 1.31 rad | 1.04 rad | bajo |
| hip_yaw punta hacia fuera | 0.66 rad | 0.47 rad | bajo |
| ankle_pitch punta abajo | 0.96 rad | 0.77 rad | bajo |
| knee flexión | 1.75 rad | 1.57 rad | bajo |

**Pendiente, por orden:**
1. **Medir en sim cuánto hip_roll hacia dentro usa la política** (`mjlab/medir_politica.py`).
   Si pasa de ~0.12 rad, limitar `left_hip_roll_joint` a (−0.4887, 0.14) y `right_hip_roll_joint`
   a (−0.14, 0.4887) en `bipedo.xml` y reentrenar.
2. Programa a bordo en la Raspberry Pi 5: IMU (BMI088, I2C) + servos + `policy.onnx` a 50 Hz,
   usando `mapa_articulaciones.json` para nombres, signos y topes.
3. Pruebas: colgado → con soporte → libre.

**Mando (Windows):** en `robot_real/mando_ps5.py` el tobillo pitch va en la cruceta izq/der
porque los gatillos R2/L2 leen +1.0 fijo en Windows. En Ubuntu (`/dev/input`) puede ser distinto.

---

## 00. ACTUALIZACIÓN 2026-10-02: simulación en Gazebo (sim2sim)

Hecho en `~/bipedo/bipedo_gazebo/` (ver su `LEEME.md`). `./simular.sh` abre Gazebo Harmonic
(el de ROS Jazzy, 8.11) con `policy.onnx` corriendo en un plugin de gz-sim. **No se tocó
nada del modelo, del servo ni de las recompensas**: el SDF se genera desde `bipedo.xml`.

- La armadura (0.029) es imprescindible: sin ella la política se cae hasta en MuJoCo.
  En Gazebo se modela con rotores `mimic` (N=100), así que hace falta **bullet-featherstone**.
- Camina sin caerse en todos los comandos, pero sigue peor que en MuJoCo
  (adelante 0.35: 49 % frente a 88 %). Descartados como causa el paso de 1 ms, la
  fricción `tanh` y el deslizamiento de los pies.

---

## 0. ACTUALIZACIÓN 2026-09-29 (mañana): camino 1 APLICADO, falta reentrenar

Leo eligió el **camino 1** (frente del modelo = −x). Hecho y verificado:

| Archivo | Cambio | Backup |
|---|---|---|
| `xmls/bipedo.xml` | regenerado con el `gen_mjcf.py` corregido (solo cambian 8 ejes: roll, rodilla y tobillos; mallas idénticas) | `xmls_backup_pie_invertido/` |
| `bipedo_constants.py` | `hip_pitch` −0.30 → **+0.30** | `.bak_pre_frente_menos_x` |
| `env_cfgs.py` | `lin_vel_x` (−0.2, 0.35) → **(−0.35, 0.2)** en rango, curriculum (etapa 0: (−0.2, 0.1)) y play | `.bak_pre_frente_menos_x` |
| `jugar_mando.py` | `FRENTE = −1`: avance y lateral negados (mirando a −x, la izquierda es −y) | `.bak_pre_frente_menos_x` |

- Hubo que `pip install fast_simplification`: sin él `gen_mjcf.py` no decima las mallas
  (44 MB en vez de 9.5 MB) y solo avisa con "decimacion fallo".
- Verificado: home +0.30 se sostiene a 0.35°, z=0.2646; empujones ±0.3 m/s OK; la
  suela va de −79 a +49 mm (punta en −x); la rodilla flexionada lleva el pie a +x.
- Prueba de 3 iteraciones con 64 entornos: carga y entrena sin errores.
- **Ojo, lados:** `left_*` está en +y. Con el frente en −x, la izquierda del robot es
  −y, así que en el modelo la pierna `left` queda físicamente a la DERECHA del robot.
  Para simular da igual (el robot es simétrico), pero para `deploy/` hay que
  mapear los IDs de servo con cuidado.
- **`std` aplicado** (Leo aprobó): `track_linear_velocity` 0.15, `track_angular_velocity`
  0.25, en `env_cfgs.py` (mismo backup `.bak_pre_frente_menos_x`).
- **Reentrenamiento lanzado** 2026-09-29 09:59, 4096 entornos, ETA ~2 h 25 min:
  `logs/rsl_rl/bipedo_velocity/2026-09-29_09-59-41`. Los resultados de la corrida vieja
  (`2026-09-28_21-00-21`) NO son comparables en `track_*` porque cambió el `std`;
  comparar con velocidad real/pedida y |wz| como en la sección 5.
- **Medido en `model_5200.pt`** con `~/unitree_rl_mjlab/medir_politica.py` (64 entornos,
  2 s de arranque + 8 s de medida, comando fijo, 0 caídas en todo):

  | Comando | Sigue (vieja → nueva) | \|wz\| (vieja → nueva) |
  |---|---|---|
  | adelante 0.35 | 67.6 % → **88.2 %** | 0.128 → **0.099** |
  | adelante 0.20 | – → 92.9 % | – → 0.065 |
  | atrás 0.20 | 48.1 % → **79.7 %** | 0.040 → 0.078 |
  | lateral 0.15 | – → 67.3 % | – → 0.064 |
  | giro 0.80 | – → 98.6 % | – |

  La vieja se midió con otro script (no se guardó): comparación orientativa.
- **Entrenamiento TERMINADO** 12:29 (2 h 29 min, 6000 it., 0 caídas). `model_6000.pt`
  medido igual: adelante 0.35 → 86.9 % (|wz| 0.100), adelante 0.20 → 90.5 %,
  atrás 0.20 → 81.5 % (|wz| 0.080), lateral 0.15 → 63.9 %, giro 0.8 → 99.6 %.
  Prácticamente igual que en 5200: la política ya estaba convergida.

---

## 1. Resumen en una frase

La instalación, el entrenamiento y el pilotaje con mando funcionan. **Pero el modelo
MuJoCo no corresponde al robot físico**: los pies están montados 180° al revés. La
política entrenada sirve para simular, **no para subirla al hardware**.

---

## 2. Lo que está instalado y funcionando

| Componente | Versión |
|---|---|
| conda | Miniconda 26.7.1 en `~/miniconda3`, env `unitree_rl_mjlab` (Python 3.11.16) |
| repo | `~/unitree_rl_mjlab`, commit `1425b15f` |
| mjlab | 1.2.0 |
| mujoco | 3.5.0 (fijado) |
| mujoco-warp | 3.5.0 |
| warp-lang | 1.12.0 (fijado) |
| torch | 2.14.0+cu130 (GPU OK) |
| rsl-rl-lib | 5.0.1 |
| scipy | 1.17.1 |

### Trampas del entorno (repetir en cualquier reinstalación)

1. **`PYTHONPATH` contaminado** con ROS Jazzy (py3.12) y los workspaces `~/Armcar`,
   `~/turtlebot3_ws`, `~/manip_ws` (py3.10). Rompe el env de Python 3.11.
   → `unset PYTHONPATH` antes de activar conda. Los scripts ya lo hacen.
2. **mjlab 1.2.0 no declara `scipy`** pero lo importa
   (`mjlab/terrains/heightfield_terrains.py`). Antes venía con trimesh 4.x; con
   trimesh 5.x ya no. → `pip install scipy` a mano.
3. **conda 26.x exige aceptar los ToS de Anaconda.** No aceptarlos: crear el env con
   `-c conda-forge --override-channels`.
4. Las libs de apt del LEEME (`libyaml-cpp-dev`, `libboost-all-dev`, `libeigen3-dev`,
   `libspdlog-dev`, `libfmt-dev`) **solo** las usa `deploy/robots/*/CMakeLists.txt`
   (C++ del robot real). No hacen falta para simular ni entrenar. **Siguen sin
   instalar** (sudo pide contraseña).

---

## 3. Entrenamiento hecho

Corrida completa: `logs/rsl_rl/bipedo_velocity/2026-09-28_21-00-21/`

- 6000/6001 iteraciones en **2 h 32 min**, 4096 entornos, 1.49 s/iteración
- 61 checkpoints + `policy.onnx` (47 entradas → 12 acciones), sin NaN
- `fell_over` = 0.0000 · episodios completos de 1000 pasos
- `track_linear_velocity` 0.9126 · `track_angular_velocity` 0.8938

### Rendimiento medido en esta GPU

| Entornos | s/iteración | Pico VRAM |
|---|---|---|
| 512 | 0.55 | 478 MiB |
| 4096 | 1.50 | 2338 MiB / 8188 (29 %) |

**4096 entra de sobra**, aunque el LEEME recomienda 2048 para GPUs de 8 GB.

---

## 4. Scripts creados (en `~/unitree_rl_mjlab/`)

| Script | Qué hace |
|---|---|
| `entrenar_bipedo.sh [num_envs]` | Entrena con nohup (4096 por defecto) + tensorboard en :6006 |
| `ver_bipedo.sh <ckpt\|ultimo> [native\|viser]` | Visor. `ultimo` = checkpoint más alto de la corrida más reciente |
| `mando_ps5.py` | Lector del DualSense por evdev (sin sudo) |
| `probar_mando.py` | Comprueba los sticks sin abrir la simulación |
| `jugar_mando.py <ckpt\|ultimo>` | Pilota el robot con el mando + lectura en vivo comando vs real |

### Detalles del mando (DualSense, `/dev/input/event21`)

- Funciona sin sudo: udev lo etiqueta como joystick (`70-uaccess.rules`).
- **Su `ABS_Y` CRECE hacia arriba**, al contrario de la convención habitual de evdev.
  Ya está corregido en `mando_ps5.py` (la propiedad `avance` **no** niega el eje).
- Flags por si conectas otro mando: `--invertir-avance`, `--invertir-lateral`,
  `--invertir-giro`.
- `jugar_mando.py` fija el yaw inicial a 0 (al entrenar es aleatorio ±180°, y por eso
  el robot parecía caminar hacia cualquier lado). Con `--yaw-libre` se deja aleatorio.
- **Sin verificar**: si los ejes `lateral` y `giro` están bien orientados. Comprobar
  con `probar_mando.py`.

---

## 5. EL PROBLEMA PRINCIPAL: el modelo no corresponde al robot

### Medido con regla en el robot real

- Desde el eje del perno del tobillo: **70 mm a la punta, 41 mm al talón**.
- Cadera a mano: **~75° hacia atrás, ~50° hacia adelante**.

### Lo que dice el modelo actual

- La suela va de **−70 mm a +41 mm** desde el tobillo → la punta (70 mm) está en **−x**.
- Pero las convenciones de las articulaciones ponen el avance en **+x**.
- **Conclusión: los pies están 180° al revés respecto a la pierna.** El robot entrena
  empujando con 41 mm de talón en vez de 70 mm de punta.

### Consecuencias medidas (con la política entrenada)

| | Adelante (+x) | Atrás (−x) |
|---|---|---|
| Velocidad real / pedida | 0.237 / 0.350 (67.6 %) | 0.096 / 0.200 (48.1 %) |
| Bamboleo \|wz\| medio | **0.128 rad/s** | 0.040 rad/s |

Avanzando **se bambolea 3.2× más**: está caminando de talón. (Estos números los
confirmó Leo con la lectura en vivo del mando, coinciden con la medición de 64
entornos a ±0.002 m/s.)

### Hipótesis descartadas (medidas, no opinadas)

| Hipótesis | Resultado |
|---|---|
| El COM adelantado por los motores de cadera | Mover el COM atrás **empeora** el avance, monótonamente. En 45 mm de recorrido solo cambia un 7 % |
| Falta de par en los servos | 4 servos saturan (knee y ankle_pitch, 2.942 N·m), pero **subir el par 2.5× solo da +3.8 %** |
| Intercambiar las piernas izq/der | No sirve: es una reflexión en `y`, no toca la asimetría adelante-atrás |

### Causa secundaria: recompensa mal escalada

`track_linear_velocity` usa `exp(−error²/std²)` con **`std = 0.5 m/s`** en un robot que
va a 0.35 m/s. Con un error de 0.113 m/s **ya cobra el 95 % del máximo**, así que no
tiene incentivo para apretar. Lo mismo en el giro (`std = 0.707` con bamboleo 0.128 →
cobra el 96.8 %).

**Propuesta (no aplicada, requiere permiso):**
```python
cfg.rewards["track_linear_velocity"].params["std"] = 0.15   # era 0.50
cfg.rewards["track_angular_velocity"].params["std"] = 0.25  # era 0.71
```
Multiplica el gradiente por ~7. Riesgo: un `std` estrecho puede volverlo nervioso.

---

## 6. El bug del generador: encontrado y corregido a medias

### Bug confirmado y ARREGLADO

`gen_mjcf.py`, función `snap()`: calculaba el signo del eje real del servo respecto al
idealizado **y lo descartaba**. Además reportaba el residuo con `abs()`, ocultando la
inversión (por eso `reporte_modelo.json` decía "residuo < 0.0001°" con la mitad de los
ejes al revés).

```python
# ANTES
e = np.array(AXIS[j], float); s = np.sign(a @ e); return e, ...
# AHORA
e = np.array(AXIS[j], float); s = np.sign(a @ e)
return s * e, ...
```
Más `AXIS_REAL[j] = e` en el bucle de `ORIG`, y `axis="{fmt(AXIS_REAL[j])}"` al escribir
la articulación.

**Con este fix el modelo es internamente coherente por primera vez**: las tres anclas
(punta del pie, flexión de rodilla, rango de cadera) coinciden en que el frente es
**−x**. El modelo original NO tenía esa coherencia.

Verificado tras regenerar: nq=19, 12 articulaciones, 1.56826 kg, `left` en +y,
`right` en −y, pose `cero` a 0.08°, y la agachada equivalente
**`hip_pitch=+0.30, knee=+0.60, ankle_pitch=−0.30`** se sostiene a **0.35°, z=0.2646**.

### Lo que NO se consiguió

Llevar el frente a **+x** (que es lo que asumen la tarea `Bipedo-Flat`, el LEEME y
`deploy/`). Se intentó de tres formas y ninguna cuadra:

1. Rotar `W` 180° + invertir `LADO`/`s_inv` → pie y cadera OK, **rodilla mal**
2. Rotar `W` sin invertir `LADO` → pie y rodilla OK, **cadera y lados mal**
3. Rotar `W` + negar también la referencia `AXIS` → sin efecto, los signos se cancelan

**Razón técnica:** `snap()` recalcula el signo comparando contra una referencia fija en
el marco. Al rotar el marco, la referencia absorbe el giro y lo cancela. Arreglarlo bien
exige **separar el eje real del eje de referencia** dentro del generador.

---

## 7. Estado de los archivos AHORA MISMO

| Archivo | Estado |
|---|---|
| `~/unitree_rl_mjlab/src/assets/robots/bipedo/xmls/` | **ORIGINAL** (funcionando, pie invertido) |
| `.../xmls_backup_pie_invertido/` | copia idéntica del original |
| `~/bipedo_mjlab/herramientas/modelo/gen_mjcf.py` | **con el fix de `snap`** |
| `.../gen_mjcf.py.bak` | original sin el fix |
| `.../cinematica.py`, `.../cero.py` | originales (con `.bak`) |
| `bipedo_constants.py` | **sin tocar** (sigue con `hip_pitch = −0.30`) |

**Ojo:** si regeneras el modelo con el `gen_mjcf.py` actual, la pose home de
`bipedo_constants.py` deja de valer (se desploma a 61.96°). Hay que cambiar
`hip_pitch` de `−0.30` a `+0.30` **a la vez**.

### Para volver atrás del todo
```bash
cd ~/unitree_rl_mjlab/src/assets/robots/bipedo && rm -rf xmls && cp -r xmls_backup_pie_invertido xmls
cp ~/bipedo_mjlab/herramientas/modelo/gen_mjcf.py.bak ~/bipedo_mjlab/herramientas/modelo/gen_mjcf.py
```

---

## 8. Decisión pendiente para retomar

**Camino 1 (recomendado): aceptar que el frente del modelo es −x.**
- Regenerar con el `gen_mjcf.py` actual
- Cambiar `hip_pitch` a `+0.30` en `bipedo_constants.py`
- Invertir el rango de `lin_vel_x` en `env_cfgs.py` a `(−0.35, +0.20)`
- Anotar la excepción respecto al LEEME y a `deploy/`
- Reentrenar (~2 h 32 min)

**Camino 2: reescribir `snap()`** para separar eje real de eje de referencia, y rotar el
marco limpiamente dejando el frente en +x. Más elegante, toca el generador a fondo.

En ambos casos, aplicar de paso el cambio de `std` de la sección 5 y reentrenar una sola
vez.

---

## 9. Comandos

```bash
cd ~/unitree_rl_mjlab
unset PYTHONPATH && conda activate unitree_rl_mjlab

# entrenar
./entrenar_bipedo.sh                 # 4096 entornos, log en logs/entrenamiento_bipedo.log
tail -f logs/entrenamiento_bipedo.log
# tensorboard: http://localhost:6006

# ver el modelo quieto
python -m mujoco.viewer --mjcf=src/assets/robots/bipedo/xmls/scene_bipedo.xml

# ver la política
./ver_bipedo.sh ultimo
./ver_bipedo.sh ultimo viser          # en el navegador, :8080

# pilotar con el mando
python probar_mando.py                # comprobar sticks
python jugar_mando.py ultimo          # pilotar

# regenerar el modelo (OJO: requiere cambiar hip_pitch a +0.30 a la vez)
cd ~/bipedo_mjlab/herramientas/modelo
python gen_mjcf.py ~/unitree_rl_mjlab/src/assets/robots/bipedo/xmls

# prueba de pie
cd ~/unitree_rl_mjlab
python ~/bipedo_mjlab/herramientas/modelo/test_pie.py src/assets/robots/bipedo/xmls/scene_bipedo.xml
```

---

## 10. Reglas de trabajo acordadas

- **No modificar sin preguntar**: `bipedo.xml`, `servo_sts3215_12v.json`,
  `bipedo_constants.py` (kp, kd, armadura, fricción, masas, rangos) ni las recompensas
  de `env_cfgs.py`.
- **No usar `sudo`** sin decir antes el comando exacto.
- Todo dentro del env conda `unitree_rl_mjlab` con Python 3.11.
- Verificar cada paso antes de seguir; si algo falla, diagnosticar la causa real antes
  de cambiar nada.
