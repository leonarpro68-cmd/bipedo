# ChaskiBot: notas de servos ST3215 y estado del proyecto (nov. 2026)

## Resumen

- **Objetivo:** saber si el servo es la versión de 12 V (30 kg·cm) o la de 7.4 V (19.5 kg·cm), solo leyendo su memoria.
- **Resultado:** lo más probable es que sean de **12 V (30 kg·cm)**, porque el voltaje máximo es 14.0 V en todos.
- **Sin confirmar:** ese límite es un registro configurable. La etiqueta del servo o el pedido siguen siendo lo que lo confirma.
- **Sorpresa:** se esperaba un servo y respondieron **seis** (IDs 1 a 6).
- **Cambios en los servos:** ninguno. Solo se enviaron PING y READ.

## Montaje

- Placa Waveshare Bus Servo Adapter (A), chip CH343, con los jumpers en B.
- Fuente de 12 V. La lectura de voltaje da 12.1–12.2 V.
- Puerto: **COM6** en la última prueba. El número puede cambiar: antes la placa figuraba como COM3.
- Bus: 1 000 000 baudios.

La primera prueba no encontró ningún puerto. Tras revisar el cable (se sospechó de él), la placa apareció como COM6.

## Lecturas

| ID | Modelo | Firmware (dir. 0-2) | V máx. | V mín. | Torque máx. | V actual | Temp. | Posición | Error |
|---|---|---|---|---|---|---|---|---|---|
| 1 | 777 | 3.10.0 | 14.0 V | 4.0 V | 1000 | 12.2 V | 33 °C | 2061 | 0x00 |
| 2 | 777 | 3.10.0 | 14.0 V | 4.0 V | 1000 | 12.1 V | 32 °C | 1545 | 0x00 |
| 3 | 777 | 3.10.0 | 14.0 V | 4.0 V | 1000 | 12.1 V | 33 °C | 1324 | 0x00 |
| 4 | 777 | 3.10.0 | 14.0 V | 4.0 V | 1000 | 12.1 V | 31 °C | 1947 | 0x00 |
| 5 | 777 | 3.10.0 | 14.0 V | 4.0 V | 1000 | 12.1 V | 32 °C | 1296 | 0x00 |
| 6 | 777 | 3.10.0 | 14.0 V | 4.0 V | **500** | 12.1 V | 32 °C | 2647 | 0x00 |

Cada ID devuelve una posición distinta y estable, por lo que son seis servos físicos.

## Qué queda abierto

- **Qué hay conectado:** ¿por qué hay seis servos en el bus si se esperaba uno?
- **Configuración previa:** los IDs consecutivos y el torque de 500 en el ID 6 indican que alguien ya los configuró. El patrón recuerda a un brazo LeRobot SO-100/SO-101, pero es una suposición.
- **Modelo 777:** se cree que ambas versiones comparten ese número, sin comprobarlo en una hoja de datos.

## Script

`leer_servo_st3215.py` (solo lectura; requiere `pyserial`):

```
python leer_servo_st3215.py         # detecta la placa CH340/CH343
python leer_servo_st3215.py COM6    # fuerza un puerto
```

- Prueba 1 000 000, 500 000 y 115 200 baudios y escanea los IDs 0-253.
- Si responden varios servos, avisa y solo muestra el primero.
- La tabla de los seis salió de un script temporal que no forma parte del proyecto.
- Se probó con un servo simulado (8 casos correctos) y con el hardware real.

## Próxima tarea probable: configurar motores nuevos (HECHO el 28 nov. 2026, ver secciones siguientes)

Nada de esto se ha hecho ni probado todavía. **Verifica las direcciones en la documentación oficial antes de escribir**, porque vienen del mapa de registros habitual de Feetech STS y no se han comprobado en este hardware.

### Precauciones

1. **Configura un motor cada vez, solo en el bus.** Si un motor nuevo comparte ID con otro ya conectado, sus respuestas chocan. Los IDs 1 a 6 ya están ocupados por los servos actuales.
2. **Comprueba la versión de cada motor antes de darle 12 V**, mirando la etiqueta. Un motor de 7.4 V no debe recibir 12 V.
3. **Escanea primero** con el script actual para ver el ID y los baudios reales de cada motor.
4. **Haz una copia de los valores** de cada motor antes de cambiarlos.
5. **Usa un script de escritura aparte** y deja `leer_servo_st3215.py` como solo lectura.

### Registros implicados

| Dirección | Registro | Nota |
|---|---|---|
| 5 | ID | Debe ser único en el bus |
| 6 | Baudios | Índice, no valor directo; conviene dejarlo en 1 000 000 como los actuales |
| 16-17 | Torque máximo | ID 1 a 5 en 1000, ID 6 en 500 |
| 40 | Activar torque | Desactivar antes de configurar para que el motor no se mueva |
| 55 | Bloqueo de EEPROM | Desbloquear para escribir y volver a bloquear para que el cambio persista |

### Secuencia propuesta

1. Conectar un solo motor nuevo.
2. Leer y guardar su ID, baudios, límites y voltaje.
3. Desactivar el torque y desbloquear la EEPROM.
4. Escribir el ID nuevo, con los demás ajustes que hagan falta.
5. Volver a bloquear la EEPROM.
6. Apagar, encender y volver a leer para confirmar que el cambio persiste.
7. Etiquetar físicamente el motor con su ID y pasar al siguiente.

### Datos que hay que decidir

- Cuántos motores nuevos son y de qué versión.
- Qué ID lleva cada articulación del bípedo.
- Si los seis servos actuales forman parte del bípedo o de otro montaje, porque eso decide qué IDs están libres.
- Qué torque máximo y límites de ángulo lleva cada articulación.

## Lote nuevo de 6 motores (28 nov. 2026)

- Los seis llegaron de fábrica con **ID 1**. Se configuraron uno a uno, solos en el bus, con IDs **1 a 6**.
- Script: `cambiar_id_st3215.py ID_NUEVO [COMx]`. Exige un solo servo en el bus, guarda copia en `backups_servos/`, desactiva torque, desbloquea EEPROM (55=0), escribe ID (5), bloquea (55=1) y verifica.
- Cada ID se comprobó tras apagar y encender la fuente: persiste.
- Todos: modelo 777, firmware 3.10.0, V máx. 14.0 V, torque máx. 1000, 1 000 000 baudios. Puerto en esta sesión: COM4.
- **Conflicto pendiente:** el primer grupo de seis servos también usa IDs 1 a 6. No pueden compartir bus con este lote sin renumerar uno de los dos grupos.

## Renumeración para tener 12 IDs únicos (28 nov. 2026)

- Con los 12 conectados en un mismo bus, los IDs 1-6 chocaban (lecturas fallidas, sin cambios en los motores).
- Se renumeró un grupo, motor a motor y solo en el bus: 1→7, 2→8, 3→9, 4→10, 5→11, 6→12. Todos persisten tras reiniciar la fuente.
- El que pasó de 6 a 12 tenía torque máx. 1000 (el ID 6 antiguo tenía 500): indica que el grupo renumerado es el lote nuevo. Confirmar con etiquetas.
- Copias previas en `backups_servos/`. Puerto en esta sesión: COM6.
- Lectura con los 12 juntos (COM6, 1 000 000 baudios): responden IDs 1-12, 0 checksums malos, todos sin error, 12.0-12.2 V, 28-31 °C, posiciones estables. ID 6 con torque 500 -> grupo antiguo = IDs 1-6, lote nuevo = IDs 7-12.

## Posición inicial: bípedo totalmente erguido (28 nov. 2026)

- Los 12 servos se calibraron en la postura erguida para que lean **2048** (escribir 128 en dir. 40 con EEPROM desbloqueada; no mueve el motor). Script: `calibrar_centro_st3215.py COMx ID...`.
- Resultado 2047-2048 en todos, torque apagado y EEPROM bloqueada. Offsets (dir. 31-32) cambiados; copias previas en `backups_servos/*_antes_calibrar_centro_*.json`.
- `posicion_inicial_erguido.json`: posición inicial = 2048 para IDs 1-12, más las lecturas crudas previas.
- Tras reiniciar la fuente: los 12 leen 2046-2049, offsets iguales, torque apagado y EEPROM bloqueada. La calibración persiste.

## Mapa de articulaciones (28 nov. 2026)

- IDs 1-6: pierna derecha, de cadera a pie. IDs 7-12: pierna izquierda, de cadera a pie.
- Orden supuesto (del modelo mjlab): hip_pitch, hip_roll, hip_yaw, knee, ankle_roll, ankle_pitch. Falta confirmarlo en el robot.
- Detalle y rangos en `mapa_articulaciones.json`. Falta medir el signo de giro de cada articulación.
- ID 6 = tobillo pitch derecho, con torque máx. 500 (el resto 1000).

## Espejo de piernas y topes (28 nov. 2026)

- `espejo_piernas.py`: la pierna derecha (1-6, torque apagado) se mueve a mano y la izquierda (7-12) la copia en espejo (4096 - pos). Probado con el robot colgado: funciona en las 6 articulaciones, con todos los signos en -1.
- Extremos medidos a mano en `extremos_piernas.json`. `poner_topes_st3215.py` escribió los límites de ángulo (dir. 9-12) en los 12: los de la derecha con 20 pasos de margen y los de la izquierda en espejo. También están en `mapa_articulaciones.json` (`tope_pasos`).
- Los IDs 1-6 tenían límites antiguos (en el marco de la calibración anterior), que fueron reemplazados. Copias en `backups_servos/*_antes_topes_*.json`.

## Control con mando PS5 (28 nov. 2026)

- Script: `mando_ps5.py` (requiere `pygame`; probado con pygame 2.6.1 y el DualSense detectado en Windows).
- Uso: `python mando_ps5.py` (control real), `--simular` (no escribe en los motores), `--probar-mando` (muestra botones y ejes), `--duracion SEG`, `--torque 500`, `--rapidez 600`.
- Probado con el robot colgado: funciona bien.

| Mando | Acción |
|---|---|
| X | Activar torque (mantiene la postura actual) |
| O | Parada: torque apagado en los 12 |
| Triángulo | Modo ESPEJO → DERECHA → IZQUIERDA |
| Options | Volver despacio a la postura erguida (2048) |
| PS | Salir (apaga el torque) |
| Cruceta ↑/↓ | Rapidez 25-100 % |
| Stick izq. Y / X | Cadera pitch / cadera roll |
| Stick der. Y / X | Rodilla / cadera yaw |
| R2 / L2 | Tobillo pitch |
| R1 / L1 | Tobillo roll |

- Botones del DualSense en pygame (comprobado): 0 X, 1 O, 2 Cuadrado, 3 Triángulo, 5 PS, 6 Options, 9 L1, 10 R1, 11-14 cruceta. Ejes: 0-1 stick izq., 2-3 stick der., 4 L2, 5 R2.
- Seguridad: empieza con torque apagado; objetivos recortados a `tope_pasos` de `mapa_articulaciones.json`; rapidez limitada por software (600 pasos/s ≈ 53°/s a tope); límite de torque al 50 %; apaga el torque al salir, con Ctrl+C, si se desconecta el mando o si falla algo.
- Si no responden los motores (fuente apagada), el script avisa y no arranca.

## Scripts del proyecto

| Script | Qué hace | Escribe en los motores |
|---|---|---|
| `leer_servo_st3215.py` | Escanea el bus y lee un servo | No |
| `cambiar_id_st3215.py ID [COMx]` | Cambia el ID de un servo solo en el bus | Sí (EEPROM) |
| `calibrar_centro_st3215.py COMx ID...` | La posición actual pasa a leer 2048 | Sí (EEPROM) |
| `poner_topes_st3215.py extremos.json` | Escribe los límites de ángulo de los 12 | Sí (EEPROM) |
| `espejo_piernas.py` | La pierna izquierda copia en espejo a la derecha | Mueve 7-12 |
| `mando_ps5.py` | Control de las 12 articulaciones con el mando PS5 | Mueve 1-12 |

Datos: `posicion_inicial_erguido.json`, `mapa_articulaciones.json`, `extremos_piernas.json`, copias en `backups_servos/`.

## Versión de los servos (confirmada por el usuario, 28 nov. 2026)

- Los 12 son STS3215 de **12 V**. El **ID 6** (tobillo pitch derecho) es la versión **HS** (alta velocidad, otra reductora): su par y velocidad difieren de los otros 11 y del modelo de simulación.
- Un repuesto estándar tardaría unas 3 semanas en llegar. Pendiente decidir: esperar o modelar el HS aparte.
- Su límite de par en 500 (los demás en 1000) viene de la configuración anterior.

## Estado del proyecto ChaskiBot (28 nov. 2026)

- **Nombre del robot:** ChaskiBot.
- **Meta:** presentarlo funcionando en la feria de mecatrónica del **10 de diciembre de 2026**.
- **Servos:** los 12 son STS3215 de 12 V. El ID 6 (tobillo pitch derecho) es la versión HS. Decisión: entrenar con él (modelarlo aparte) y cambiarlo después de la feria; el repuesto tarda ~3 semanas.
- **IMU:** YBX-BMI088 (Bosch BMI088, acelerómetro + giroscopio, 6 ejes), 24 × 25 mm.
- **Prueba con mando PS5:** 5 min con el robot colgado, modos espejo / derecha / izquierda, sin fallos.

### Pendiente antes de desplegar la política (por prioridad para la feria)

1. ~~Modelar el servo HS del ID 6 y reentrenar.~~ **Resuelto el 28 nov. 2026** sin reentrenar: el HS se cambió de sitio a la cadera yaw derecha (ahora **ID 3**), que casi no carga, y el servo estándar que estaba ahí pasó al tobillo pitch derecho (ahora **ID 6**). Los dos se recalibraron a 2048 y se les reescribieron los topes. Probado colgado con `mando_ps5.py`: el tobillo recorre todo su rango (1549–2837) y la cadera yaw gira en espejo. El HS (ID 3) mantiene el límite de par en 500. El tobillo pitch se mueve ahora con la cruceta izquierda/derecha, porque los gatillos R2/L2 de este mando leen +1.0 fijo en Windows.
2. Corregir el mapeo modelo ↔ IDs: en el modelo MuJoCo el frente es −x y las articulaciones `left_*` son físicamente la pierna DERECHA; `mapa_articulaciones.json` usa los nombres al revés. Medir también el signo de cada servo y la postura inicial (la política parte agachada: cadera +0.30, rodilla +0.60, tobillo −0.30 rad).
3. Programa a bordo en la Raspberry Pi 5: IMU + servos, `policy.onnx` a 50 Hz.
4. Pruebas: colgado → con soporte → libre.
5. Otros: el límite de par de 500 ahora lo tiene el HS (ID 3); el ID 6 ya está en 1000; ~~la rodilla gira ±90° (cerrar el lado que no corresponde)~~ hecho el 28 nov. 2026: topes ID 4 = 1027–2125 e ID 10 = 1971–3069; doblan solo hacia el lado correcto, más ~4° de hiperextensión.

La simulación y el entrenamiento están en el PC Ubuntu y en GitHub `leonarpro68-cmd/bipedo` (`ESTADO.md`, `README.md`, última actualización 2 oct. 2026).
