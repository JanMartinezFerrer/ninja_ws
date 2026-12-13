# Protocolo PC ↔ base Ninja

Formato de las tramas, mensajes y comportamiento del firmware de este repositorio. La implementación de
referencia está en `lib/protocol/protocol.h` y `lib/protocol/protocol.cpp`. El PC (ROS 2) debe usar esos
mismos ficheros (ver [README, apartado 6](README.md#6-usar-desde-ros-2)).

| | |
|---|---|
| Versión de firmware (`fw_version`) | **1** |
| Enlace | PC ↔ USB ↔ ESP master ↔ ESP-NOW ↔ ESP robot ↔ UART 460 800 ↔ Teensy. Las ESP reenvían las tramas sin tocarlas |
| Puerto en el PC | USB nativo de la ESP master (`/dev/esp_master`, CDC). La velocidad en baudios se ignora |
| Ritmo | Teensy → PC: ENC a 100 Hz, STATUS a 1 Hz y por eventos. ESP robot → PC: IMU a 100 Hz. PC → Teensy: CMD_VEL a 100 Hz |
| Orden de ruedas | Siempre **F, RL, RR** (delantera, trasera izquierda, trasera derecha) |
| Signo | Positivo = la rueda gira en positivo alrededor de su propio eje, que apunta hacia fuera del robot (regla de la mano derecha) |
| Bytes | Little-endian en todos los campos de más de 1 byte. Floats IEEE 754 de 32 bits |

---

## 1. Trama

Todas las tramas, en los dos sentidos, tienen la misma forma antes de codificar:

| Offset | Campo | Tipo | Contenido |
|---|---|---|---|
| 0 | `type` | uint8 | Tipo de mensaje (sección 3) |
| 1 | `seq` | uint8 | Contador de tramas enviadas por ese lado: +1 cada trama, de 255 vuelve a 0 |
| 2 … 2+N−1 | `payload` | N bytes | Depende de `type` |
| 2+N, 3+N | `crc` | uint16 | CRC-16 de los bytes 0 … 2+N−1, **byte bajo primero** |

Después se codifica con **COBS** y se añade un **`0x00`** al final como delimitador.

### Enviar
1. Montar `type, seq, payload`.
2. Calcular el CRC-16 sobre esos bytes y añadirlo (byte bajo, byte alto).
3. Codificar todo con COBS.
4. Añadir `0x00`.

Esto es `encode_frame()`.

### Recibir
1. Guardar bytes hasta recibir un `0x00`. Un `0x00` sin nada antes se ignora.
2. Deshacer COBS sobre lo guardado (sin el `0x00`).
3. Comprobar que hay al menos 4 bytes y que el CRC coincide. Si no, **descartar la trama** y seguir.
4. Comprobar que la longitud del payload es la de ese `type`. Si no, descartar.
5. Si el `type` es desconocido, ignorarlo sin contarlo como error.

Los pasos 2 y 3 son `decode_frame()`. Si se pierde o se corrompe un byte, solo se pierde esa trama:
el siguiente `0x00` vuelve a sincronizar. Más de 64 bytes sin `0x00` son basura y se descartan.

### CRC-16/CCITT-FALSE
Polinomio `0x1021`, valor inicial `0xFFFF`, sin reflexión ni XOR final.
Comprobación: `"123456789"` (ASCII) → `0x29B1`.

### COBS
Cada `0x00` de la trama se sustituye por la distancia hasta el siguiente cero, y se añade un primer byte
con la distancia al primero. El resultado no contiene ningún `0x00`. Ejemplo: `11 22 00 33` → `03 11 22 02 33`.
Añade 1 byte a la trama, más el `0x00` final.

### Por la radio
Las ESP no decodifican nada: cortan el flujo de bytes en cada `0x00` y mandan **una trama entera por paquete
ESP-NOW** (unicast entre las dos MAC fijadas en `link_config.h`, con ACK y reintentos de la radio). Al otro
lado escriben el paquete tal cual. El CRC protege de punta a punta, del PC a la Teensy.

---

## 2. Unidades

| Magnitud | Unidad en el cable | Conversión en el PC |
|---|---|---|
| Velocidad de rueda (CMD_VEL) | int32, **mrad/s** de rueda | `mrad_s = round(ω_rad_s · 1000)`; un `NaN` se envía como 0 |
| Posición de rueda (ENC) | int32, **micropasos enviados**, acumulados | 1600 = 1 vuelta de rueda (`STEPS_PER_WHEEL_REV`: 200 pasos × 8 micropasos, transmisión directa) → `rad = cnt · 2π / 1600` |
| Tiempo (ENC, IMU) | uint32, **µs** del reloj de quien envía | da la vuelta cada 71,6 min. ENC usa el reloj de la Teensy e IMU el de la ESP robot: **no son comparables** |
| Velocidad angular (IMU) | 3 × float, **rad/s** | directo a `sensor_msgs/Imu.angular_velocity` |
| Aceleración (IMU) | 3 × float, **m/s²** | directo a `linear_acceleration` |

Las ruedas van en unidades de **rueda** (lo que pide `JointState`): el PC no necesita saber la reductora ni los
micropasos, salvo `STEPS_PER_WHEEL_REV` para pasar de cuentas a radianes.

⚠️ **ENC no es un encoder.** Son los pasos que la Teensy ha mandado a los drivers (lazo abierto). Si un motor
pierde pasos (aceleración excesiva, rueda bloqueada), el contador no se entera. Para eso está la fusión con la
IMU y la odometría visual en el EKF.

---

## 3. Mensajes

| `type` | Nombre | Origen → destino | Payload | Cuándo |
|---|---|---|---|---|
| `0x01` | ENC | Teensy → PC | 16 B | 100 Hz, siempre (también con motores deshabilitados) |
| `0x02` | STATUS | Teensy → PC | 13 B | 1 Hz, como respuesta a cada CTRL y cuando cambia el watchdog |
| `0x03` | IMU | ESP robot → PC | 28 B | 100 Hz, cuando la IMU está detectada y calibrada |
| `0x10` | CMD_VEL | PC → Teensy | 12 B | 100 Hz, una por ciclo de control |
| `0x11` | CTRL | PC → Teensy | 5 B | Cuando haga falta |

Cada origen lleva su propio `seq`: la Teensy uno para ENC y STATUS, la ESP robot otro para IMU. Para contar
tramas perdidas, el PC debe seguir los dos por separado.

### ENC `0x01`: pasos

| Offset | Campo | Tipo | |
|---|---|---|---|
| 0 | `ts_us` | uint32 | `micros()` de la Teensy en el momento de la lectura |
| 4 | `cnt[0..2]` | 3 × int32 | Micropasos acumulados F, RL, RR |

- Los contadores **nunca se reinician solos** (solo con CTRL 4). Al llegar a +2 147 483 647 pasan a
  −2 147 483 648. Eso es normal; ver la sección 5.
- El tiempo y los 3 contadores se leen en la misma sección crítica: son del mismo instante.

### STATUS `0x02`: estado de la Teensy y depuración del enlace

| Offset | Campo | Tipo | |
|---|---|---|---|
| 0 | `fw_version` | uint8 | Versión de firmware (hoy 1) |
| 1 | `state` | uint8 | bit 0: motores habilitados · bit 1: watchdog disparado |
| 2 | `last_ctrl` | uint8 | Código de la última CTRL recibida (0 si ninguna): sirve de confirmación |
| 3 | `rx_bad` | uint16 | Tramas descartadas por la Teensy (COBS, CRC o longitud) + desbordamientos de su UART, desde que arrancó |
| 5 | `rx_bytes` | uint32 | Bytes que ha recibido la UART de la Teensy desde que arrancó |
| 9 | `uptime_ms` | uint32 | ms desde que arrancó la Teensy |

- **bit 1, watchdog:** no ha llegado ninguna CMD_VEL válida en los últimos 100 ms. Está a 1 en reposo
  (al arrancar, o con los motores deshabilitados) y es normal.
- `rx_bad` y `rx_bytes` son para depurar el enlace, y la ESP master los enseña en su pantalla:
  - `rx_bytes` no sube mientras el PC envía → no le llega nada a la Teensy: cable GPIO18 → pin 0.
  - `rx_bad` sube sin parar → el problema es eléctrico (ruido en la UART, masa), no de programa.

### IMU `0x03`: giroscopio y acelerómetro (MPU6500)

| Offset | Campo | Tipo | |
|---|---|---|---|
| 0 | `ts_us` | uint32 | `micros()` de la ESP robot |
| 4 | `gyro[0..2]` | 3 × float | Velocidad angular en rad/s, sin bias |
| 16 | `acc[0..2]` | 3 × float | Aceleración en m/s², sin offset (incluye la gravedad) |

- **Sin orientación:** la ESP no filtra nada. La fusión (gyro, acc, pasos de las ruedas y odometría visual) la
  hace el EKF en el PC. Sin magnetómetro, un filtro de orientación en la ESP no aportaría yaw absoluto.

- Ejes: los de la IMU tal como está montada. Si no coinciden con `base_link`, la rotación va en el URDF.
- Tras encender, la ESP espera a que el robot esté quieto y mide el bias del giroscopio (2 s, hasta 12 s si se
  mueve). Mientras tanto **no envía IMU** y tampoco reenvía tramas: el watchdog de la Teensy deja los
  motores parados.
- Si la IMU deja de responder, se dejan de enviar tramas IMU y la ESP la reintenta cada segundo (con nueva
  calibración del giroscopio).
- La IMU no lleva covarianzas: se ponen en el PC.
- **En ROS 2:** `sensor_msgs/Imu` sin orientación se marca con `orientation_covariance[0] = -1`. En el EKF
  (`robot_localization`) usa la velocidad angular en z y, si quieres, las aceleraciones x/y; nunca orientación.

### CMD_VEL `0x10`: consigna de velocidad

| Offset | Campo | Tipo | |
|---|---|---|---|
| 0 | `vel[0..2]` | 3 × int32 | mrad/s de rueda F, RL, RR |

- Se **satura** a ±35 000 mrad/s (`WHEEL_VMAX`), no se descarta.
- Por debajo de 100 mrad/s (`WHEEL_VMIN`) la rueda **se para**. Con consignas más lentas el periodo entre pasos
  es tan largo (2 mrad/s → ~1 s) que el siguiente cambio de velocidad no se aplica hasta que acaba.
- Con los motores deshabilitados **se ignora** (y no alimenta el watchdog).
- La Teensy aplica la consigna tal cual, **sin rampa**: la aceleración la limita ros2_control. Un escalón
  grande hace perder pasos a los motores sin que nadie se entere.

### CTRL `0x11`: órdenes

| Offset | Campo | Tipo | |
|---|---|---|---|
| 0 | `cmd` | uint8 | 1: habilitar motores · 2: deshabilitar · 3: pedir STATUS · 4: poner los contadores a 0 |
| 1 | `arg` | uint32 | Reservado, enviar 0 |

- La Teensy responde **siempre** con un STATUS con `last_ctrl = cmd`.
- `4` (reset de contadores) es solo para pruebas.

---

## 4. Comportamiento

**Arranque de la Teensy**
1. Envía un `0x00` suelto (para sincronizar) y empieza a enviar ENC a 100 Hz.
2. Envía un STATUS con los motores **deshabilitados** (EN en alto). Los motores no se mueven nunca hasta
   recibir CTRL 1.

**Watchdog (100 ms)**
- Si en 100 ms no llega una CMD_VEL válida, para las 3 ruedas al momento, activa el bit 1 y envía un STATUS.
- Se recupera solo con la siguiente CMD_VEL válida: se apaga el bit 1 y envía otro STATUS.
- Es lo que para el robot si se cae la radio, se cuelga una ESP o el PC deja de enviar.

**Errores**

| Qué recibe | Qué hace |
|---|---|
| CRC incorrecto o COBS inválido | Descarta la trama, `rx_bad + 1` |
| `type` conocido con longitud incorrecta | Descarta la trama, `rx_bad + 1` |
| Desbordamiento de la UART (*overrun*) | Lo borra (si no, la UART del i.MX RT se queda sorda) y `rx_bad + 1` |
| `type` desconocido (también IMU, que no es para ella) | La ignora (así un PC más nuevo puede hablar con un firmware viejo) |
| `seq` saltado | Nada: los datos son absolutos |
| CMD_VEL fuera de rango | La satura a ±35 000 mrad/s |

**Las ESP**
- Solo aceptan paquetes de la MAC de su pareja; el resto se ignora.
- Si la cola de recepción se llena (32 paquetes), descartan los nuevos; el protocolo lo tolera.
- Más de 64 bytes sin `0x00` por la UART o el USB se descartan como basura.

---

## 5. Cómo debe trabajar el PC (hardware_interface)

Un `SystemInterface` de ros2_control con 3 joints (F, RL, RR: comando `velocity`, estado `position` +
`velocity`) y la IMU como `<sensor>` dentro del mismo `<ros2_control type="system">` (estado
`angular_velocity.x/y/z`, `linear_acceleration.x/y/z`; `imu_sensor_broadcaster` pide también `orientation.x/y/z/w`). Así
`joint_state_broadcaster` e `imu_sensor_broadcaster` publican, y cualquier controlador puede leer la IMU.
La IMU no trae orientación: exporta `orientation` fija (0, 0, 0, 1) y márcala como no válida (covarianza −1).

**Arrancar** (`on_configure` / `on_activate`)
1. Abrir el puerto, **enviar un `0x00` suelto** y descartar todo lo recibido hasta el primer `0x00`.
2. Lanzar un **hilo lector** que decodifica todo lo que llega y guarda la última ENC, la última IMU y el
   último STATUS (con mutex). `read()` y `write()` no deben bloquear nunca: entre el PC y la Teensy hay dos
   saltos de radio.
3. Enviar CTRL 3 y esperar un STATUS (máximo 2 s); comprobar `fw_version`. Si no llega o no coincide → error.
   **Reenviar la CTRL cada 200 ms** mientras se espera: la respuesta puede perderse en la radio, o ser la
   primera trama tras abrir el puerto y caer en el descarte del paso 1. CTRL 1, 2 y 3 se pueden repetir.
4. Tomar la primera ENC como origen de posición. No pedir el reset de contadores.
5. Enviar CTRL 1 y esperar un STATUS con `last_ctrl = 1` y el bit 0 a 1.

**Cada ciclo** (`read` / `write`, 100 Hz)
- `read()`: copiar lo último que guardó el hilo.
- Posición y velocidad, entre la ENC anterior (`cnt₀`, `ts₀`) y la nueva (`cnt₁`, `ts₁`):
  ```
  dcnt = (int32_t)(cnt1 - cnt0)      // resta en int32: correcta aunque el contador dé la vuelta
  dt   = (uint32_t)(ts1 - ts0) * 1e-6 // ídem con el tiempo
  posición  += dcnt * 2π / 1600       // acumular en double
  velocidad  = dcnt * 2π / 1600 / dt
  ```
  Usar siempre `ts_us`, **nunca** el reloj del PC: la radio y el USB llegan con retrasos variables.
- IMU: copiar gyro y acc a sus state interfaces.
- Si pasan `enc_timeout_ms` **sin ninguna ENC válida** → enlace caído. **No devolver `ERROR`**: ros2_control
  pararía los controladores y no se recuperan solos. La Teensy ya ha parado las ruedas por su watchdog;
  `read()` pone las velocidades (y la IMU) a 0, mantiene la posición y espera. `write()` envía CMD_VEL a 0 y
  la rampa de aceleración vuelve a empezar desde 0. Cuando vuelve la ENC, esa ENC es el nuevo origen.
- Si el USB se desconecta (`ioctl` devuelve `EIO`, o la lectura da error), el hilo lector cierra el puerto y lo
  reabre cada 500 ms hasta que `/dev/esp_master` vuelve.
- Si `ts_us` salta hacia atrás o más de 1 s, la Teensy se ha reiniciado (contadores a 0): nuevo origen.
- Si el STATUS dice motores deshabilitados estando activo (Teensy reiniciada), `write()` reenvía CTRL 1 cada 1 s.
- Si pasan 100 ms sin IMU → avisar en el log (la base sigue funcionando sin IMU).
- `write()`: enviar una CMD_VEL con `round(ω · 1000)` por rueda.

**Parar** (`on_deactivate`): enviar CTRL 2.

---

## 6. Ejemplos de bytes

Generados con `encode_frame()`. Primero la trama sin codificar, luego lo que va por el cable.

**CTRL habilitar** (`seq = 0`)
```
sin COBS : 11 00 | 01 00 00 00 00 | 85 D4
cable    : 02 11 02 01 01 01 01 03 85 D4 00
```

**CMD_VEL** F = 1 rad/s, RL = −1, RR = 0,5 (`seq = 1`)
```
sin COBS : 10 01 | E8 03 00 00  18 FC FF FF  F4 01 00 00 | EC 62
cable    : 05 10 01 E8 03 01 07 18 FC FF FF F4 01 01 03 EC 62 00
```

**ENC** `ts_us = 10000`, cuentas 3200, −3200, 1 (`seq = 5`)
```
sin COBS : 01 05 | 10 27 00 00 | 80 0C 00 00  80 F3 FF FF  01 00 00 00 | 2E 0B
cable    : 05 01 05 10 27 01 03 80 0C 01 06 80 F3 FF FF 01 01 01 03 2E 0B 00
```

**STATUS** fw 1, habilitado + watchdog, `last_ctrl = 1`, `rx_bad = 0`, `rx_bytes = 1234`, `uptime = 1500 ms` (`seq = 6`)
```
sin COBS : 02 06 | 01 03 01 00 00 D2 04 00 00 DC 05 00 00 | 8C E4
cable    : 06 02 06 01 03 01 01 03 D2 04 01 03 DC 05 01 03 8C E4 00
```

**IMU** `ts_us = 20000`, gyro (0, 0, 0), acc (0, 0, 9,80665) (`seq = 9`)
```
sin COBS : 03 09 | 20 4E 00 00 | 00 00 00 00  00 00 00 00  00 00 00 00 | 00 00 00 00  00 00 00 00  0A E8 1C 41 | D0 46
cable    : 05 03 09 20 4E 01 01 01 01 01 01 01 01 01 01 01 01 01 01 01 01 01 01 01 01 01 07 0A E8 1C 41 D0 46 00
```
