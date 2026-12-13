# Base Ninja: firmware de la Teensy y del enlace ESP-NOW

Firmware de la base omnidireccional (3 omniwheels) del Ninja. Un mismo proyecto de PlatformIO graba
**tres placas**, un entorno para cada una:

| Entorno | Placa | Dónde | Qué hace |
|---|---|---|---|
| `teensy40` | **Teensy 4.0** | En la base | Mueve los 3 motores paso a paso y devuelve los pasos dados |
| `esp_master` | **AtomS3R** | En el USB del PC | Puente USB ↔ ESP-NOW. En su pantalla, el estado del enlace |
| `esp_robot` | **ESP32-S3 N16R8** | En la base | Puente ESP-NOW ↔ UART con la Teensy. Lee la IMU (MPU6500) y envía gyro y acc a 100 Hz |

```
 PC (ROS 2)            ESP master              ESP robot                     Teensy 4.0           Base
┌─────────────┐ USB  ┌────────────┐ ESP-NOW ┌──────────────┐ UART 460800 ┌──────────────┐ STEP/DIR ┌─────────────┐
│ hardware_   │ ───► │ puente     │ ──────► │ puente       │ ──────────► │ CMD_VEL,CTRL │ ───────► │ 3 × TMC2209 │─► 3 motores
│ interface   │ ◄─── │ + pantalla │ ◄────── │ + IMU 100 Hz │ ◄────────── │ ENC 100 Hz,  │   EN     │             │
└─────────────┘      └────────────┘         └──────┬───────┘             │ STATUS       │          └─────────────┘
                                                   │ I2C                 └──────────────┘
                                                MPU6500
```

Las ESP reenvían las tramas sin tocarlas: el PC habla con la Teensy como si estuviera conectada por USB, y
además recibe las tramas IMU. Formato byte a byte: **[PROTOCOL.md](PROTOCOL.md)**.

**Estado:** probado en el robot. La cadena PC → Teensy funciona, ENC e IMU llegan a 100 Hz sin pérdidas, y
pines, signos y pasos por vuelta están comprobados. Falta el `hardware_interface` de ROS 2 (otro repositorio).

## Ficheros

```
include/config.h          Teensy: pines, mecánica, tiempos, UART              ← lo que se ajusta
include/link_config.h     ESP: MACs, canal, pines de la UART y de la IMU      ← lo que se ajusta
lib/protocol/             tramas, CRC, COBS (lo usa también ROS 2)
lib/motors/               motores (STEP/DIR con temporizadores) y contador de pasos
lib/espnow_link/          puente ESP-NOW (las dos ESP)
lib/imu_mpu9250/          MPU9250/MPU6500: lectura y calibración
src/base/                 firmware de la Teensy (FreeRTOS)
src/master/               firmware de la ESP master
src/robot/                firmware de la ESP robot
test/teensy40/            test en la Teensy: pasos de cada rueda
test/esp_robot/           test en la ESP robot: IMU
tools/install_udev.sh     enlaces fijos /dev/esp_master, /dev/esp_robot, /dev/teensy_ninja
```

## Requisitos

- VS Code + extensión **PlatformIO** (descarga sola las toolchains, FreeRTOS, Unity y M5Unified).
- En Linux, las reglas udev de PJRC para grabar la Teensy: <https://www.pjrc.com/teensy/00-teensy.rules>.

## 1. Primera vez en cada PC

1. **Enlaces fijos.** Conecta **solo** la ESP master por USB y ejecuta:
   ```bash
   ./tools/install_udev.sh esp_master
   ```
   Crea `/dev/esp_master` (pide sudo) e imprime su MAC lista para `link_config.h`:
   ```
   constexpr uint8_t MAC_MASTER[6] = { 0xB4, 0x3A, 0x45, 0xBC, 0x9D, 0xD0 };
   ```
   Repite con **solo** la ESP robot (`./tools/install_udev.sh esp_robot`) y con la Teensy
   (`./tools/install_udev.sh teensy_ninja`). Con varias conectadas, pasa el puerto:
   `./tools/install_udev.sh esp_robot /dev/ttyACM0`, y comprueba que la MAC impresa es la de esa placa.
2. **MACs.** Las de las placas actuales ya están en `include/link_config.h`. Si cambias una placa, pega su
   línea. Sin ellas las ESP no se hablan.

## 2. Conexiones

| Desde | Hasta | Notas |
|---|---|---|
| ESP robot **GPIO18** (TX) | Teensy **pin 0** (RX1) | Cruzado: TX con RX |
| ESP robot **GPIO17** (RX) | Teensy **pin 1** (TX1) | |
| ESP robot **GND** | Teensy **GND** | Masa común, imprescindible |
| ESP robot **5V** | 5 V de la base | O alimentada por su USB |
| IMU **SDA** / **SCL** | ESP robot **GPIO8** / **GPIO9** | |
| IMU **VCC / GND** | ESP robot 3V3 / GND | |
| ESP master USB-C | PC | Es el puerto que usa ROS 2 |

Las dos placas funcionan a 3,3 V: la UART va directa, sin adaptador. Monta la **IMU plana**.

> ⚠️ **La Teensy no puede estar conectada al PC por USB con el robot encendido** (diseño de la placa).
> Para grabarla: robot apagado, Teensy al PC, *Upload*, desconectar. La ESP robot sí se puede conectar
> por USB con el robot encendido.

## 3. Grabar

Elige el entorno en la barra de abajo de PlatformIO y pulsa → *Upload* (o desde el terminal,
`pio run -e esp_master -t upload`):

1. ESP master conectada al PC: `esp_master`.
2. ESP robot conectada al PC: `esp_robot`.
3. Teensy conectada al PC, robot apagado: `teensy40`.

Después solo hace falta la ESP master en el PC: desconecta las otras, enciende la base.

> Si una placa no se deja grabar, ponla en modo descarga y vuelve a pulsar *Upload*:
> - **AtomS3R:** mantén pulsado su botón de reset unos 2 s, hasta que se encienda el LED verde.
> - **ESP32-S3 (robot):** mantén pulsado **BOOT**, pulsa y suelta **RST**, y suelta BOOT.
> - **Teensy:** el primer intento suele dar `error writing to Teensy` y el segundo, automático, graba
>   (`Booting`, `SUCCESS`). Si se queda en `Waiting for Teensy device...`, pulsa su botón.

## 4. Encender y comprobar: la pantalla de la ESP master

Enciende la base con **el robot quieto y plano**: la ESP robot mide el bias del giroscopio al arrancar (2 s,
hasta 10 s más si se mueve). **No toques BOOT al encender**: arrancaría en modo descarga.

La pantalla de la ESP master se actualiza cada segundo:

| Línea | Qué es | Si está mal |
|---|---|---|
| `IMU` + Hz | Tramas IMU de la ESP robot (100 Hz). Verde = llegan | Rojo: ESP robot apagada, sin IMU o calibrando |
| `ENCODERS` + Hz | Tramas ENC de la Teensy (100 Hz). Verde = llegan | Rojo: Teensy sin firmware o apagada, o el cable pin 1 → GPIO17 |
| `pc>rb N/s fail N` | Tramas/s que el PC manda al robot, y las que la radio no confirmó | `fail` sube: el robot no recibe por radio |
| `T rx N B/s bad N` | Del STATUS de la Teensy: bytes/s que le llegan por la UART y tramas descartadas | **Rojo** (el PC manda y a la Teensy no le llega nada): cable GPIO18 → pin 0. `bad` sube: ruido en la UART |
| `ctrl N EN WD fw1` | Último CTRL recibido, `EN` = motores habilitados, `WD` = parados por el watchdog, versión del firmware | `ctrl 0` con el PC mandando: no le llegan las órdenes |
| `T no STATUS` | La Teensy no manda STATUS desde hace 2,5 s | Teensy apagada o sin firmware |

Sin ningún programa en el PC, `pc>rb` está a 0 y `WD` activo: es lo normal.

## 5. IMU: calibración

| Arranque | Qué hace |
|---|---|
| Cada arranque | Carga de la NVS el offset del acelerómetro y mide el bias del giroscopio |
| Primer arranque (NVS vacía) | Además calibra el acelerómetro (robot quieto y plano) y lo guarda |
| **Pulsando BOOT con la ESP robot en marcha** | Recalibra acelerómetro y giroscopio (robot quieto y plano, ~3 s) y guarda el acelerómetro. Mientras dura, la radio se para y el watchdog de la Teensy frena los motores |

- **Giroscopio:** espera a que el robot esté quieto (variación < 2 °/s en ventanas de 0,5 s, hasta 10 s), toma
  200 muestras a 100 Hz y su media es el bias. No se guarda: cambia en cada encendido y con la temperatura.
- **Acelerómetro:** con las mismas muestras, x e y pasan a 0 y z a ±1 g. La postura de la calibración queda
  como "horizontal". Solo offset, no escala. **Hazlo con la ESP ya montada en el robot.**

Los mensajes salen por el USB de la ESP robot: `pio device monitor -e esp_robot`. La IMU es un **MPU6500**
(WHO_AM_I 0x70), sin magnetómetro. La ESP no calcula orientación: el EKF del PC fusiona gyro y acc con los
pasos y la odometría visual.

## 6. Usar desde ROS 2

El `hardware_interface` (`SystemInterface` de ros2_control) sigue
[PROTOCOL.md, sección 5](PROTOCOL.md#5-cómo-debe-trabajar-el-pc-hardware_interface).

1. **Copia `lib/protocol/protocol.h` y `lib/protocol/protocol.cpp` sin modificarlos** en el paquete y
   añade `protocol.cpp` a la librería en `CMakeLists.txt`. Fuera de la Teensy solo se compila la parte sin
   Arduino. Si cambia el protocolo, vuelve a copiarlos.
2. Puerto en el URDF: `/dev/esp_master`.
3. Joints F, RL, RR con comando `velocity` y estado `position` + `velocity`; la IMU como `<sensor>` en el
   mismo `<ros2_control>`. 1600 micropasos = 1 vuelta de rueda (`STEPS_PER_WHEEL_REV`).
4. Rampas de aceleración en el controlador: la Teensy no las hace.
5. Cinemática (ejes ROS: x adelante, y izquierda; ruedas a 120°, F delante, RL a 120°, RR a 240°; radio de
   rueda r = 0,03 m, centro → rueda R = 0,08 m; rueda positiva = mano derecha con el pulgar hacia fuera):
   ```
   ω_F  = (        − vy − R·wz) / r
   ω_RL = ( 0.866·vx + 0.5·vy − R·wz) / r
   ω_RR = (−0.866·vx + 0.5·vy − R·wz) / r
   ```
   Hacia delante: F quieta, RL positiva, RR negativa. Giro antihorario: las tres negativas. Es la matriz de
   `omni_controller` (C = F, A = RL, B = RR) con sus ejes girados y el signo de rueda contrario.

## 7. Tests en las placas

Cada entorno tiene sus tests: `pio test -e teensy40` y `pio test -e esp_robot` (o 🧪 *Test* en la barra).
**Dejan grabado un firmware de test: al terminar, vuelve a grabar el normal** (→ *Upload*).

| Entorno | Condiciones | Qué comprueba |
|---|---|---|
| `teensy40` | Teensy por USB (robot apagado) | Cada rueda en los dos sentidos: los pasos generados coinciden con la consigna (±2 %) y las demás no se mueven; las 3 a VMAX; saturación; reset del contador |
| `esp_robot` | IMU conectada, robot quieto y plano | Escaneo del bus I2C, WHO_AM_I, 1000 lecturas I2C sin error, acelerómetro (1 g, en z, ruido), giroscopio (bias y calibración). Los del magnetómetro salen como ignorados (el MPU6500 no tiene). No toca la NVS |

Para ver todo lo que imprime la placa: `pio test -e teensy40 -v`.

## 8. Ajustes

**`include/config.h`** (Teensy)

| Parámetro | Valor | Qué es |
|---|---|---|
| `PIN_DIR_*`, `PIN_STEP_*` | F 6/7, RL 8/9, RR 4/5 | Pines DIR/STEP (2/3 es otro actuador, no se usa) |
| `PIN_EN` | 21 | EN común, LOW = habilitado |
| `MOTOR_STEPS`, `MSTP` | 200, 8 | Pasos por vuelta del motor; micropasos (MS1/MS2 a masa = 8) |
| `GEAR_RATIO` | 1 | Transmisión directa: 200 × 8 = 1600 micropasos por vuelta de rueda (comprobado: a 1 rad/s una vuelta tarda 6,3 s) |
| `WHEEL_VMAX` | 35 000 | Velocidad máxima de rueda en mrad/s |
| `WHEEL_VMIN` | 100 | Por debajo (mrad/s) la rueda se para: un periodo de paso largo retrasa el siguiente cambio de velocidad |
| `MOTOR_SIGN` | −1 ×3 | −1 si DIR alto gira esa rueda en negativo (comprobado en las tres) |
| `BASE_PORT`, `BASE_BAUD` | `Serial1`, 460 800 | UART con la ESP robot |
| `ENC_PERIOD_US`, `WATCHDOG_MS` | 10 000, 100 | ENC a 100 Hz; sin CMD_VEL durante este tiempo → parar |
| `FW_VERSION` | 1 | Súbela si cambia el protocolo; el PC la comprueba |

**`include/link_config.h`** (ESP)

| Parámetro | Valor | Qué es |
|---|---|---|
| `MAC_MASTER`, `MAC_ROBOT` | ver fichero | MAC de la AtomS3R y de la ESP32-S3 (`install_udev.sh` las imprime) |
| `ESPNOW_CHANNEL` | 1 | Canal de radio, el mismo en las dos |
| `UART_TX_PIN`, `UART_RX_PIN`, `UART_BAUD` | 18, 17, 460 800 | UART de la ESP robot con la Teensy |
| `IMU_SDA_PIN`, `IMU_SCL_PIN`, `IMU_I2C_HZ` | 8, 9, 400 000 | I2C de la IMU |
| `IMU_ADDR`, `MAG_ADDR` | 0x68, 0x0C | IMU (AD0 a masa) y AK8963 (no se usa) |
| `PIN_BUTTON` | 0 | BOOT de la ESP robot: pulsado con la placa en marcha = recalibrar la IMU |

## 9. Problemas frecuentes

| Síntoma | Causa / solución |
|---|---|
| `T rx 0 B/s` en rojo, `ctrl 0`: llegan ENC pero la Teensy no obedece | No le llega nada por el pin 0: **contacto flojo en el cable GPIO18 → pin 0** (ya pasó a ratos y se arregló moviendo el cable). Repasa esas soldaduras. Medir 3,3 V en el pin 0 no prueba nada: la Teensy tiene pull-up |
| `bad` sube | Ruido en la UART ESP robot ↔ Teensy (o desbordamientos, que `protocol.cpp` borra y cuenta): cable más corto, masa común |
| `fail` sube | El robot no recibe por radio: ESP robot apagada, MACs mal o demasiado lejos |
| `ENCODERS` en rojo | Teensy apagada o sin firmware, o el cable pin 1 → GPIO17 |
| `IMU` en rojo | ESP robot calibrando (espera 12 s) o IMU no detectada: `pio test -e esp_robot` (el escaneo I2C dice qué hay en el bus) |
| La ESP robot no arranca el programa | Arrancó con BOOT pulsado (modo descarga): pulsa RST |
| No existe `/dev/esp_master` | `./tools/install_udev.sh esp_master` con solo esa placa conectada |
| Los motores no se mueven | Falta CTRL 1 (habilitar, `EN`), la consigna no llega a 100 Hz (`WD`) o los drivers sin alimentación |
| Una rueda gira al revés | `MOTOR_SIGN` en `config.h` |
| La rueda va al doble o a la mitad | `GEAR_RATIO` o `MSTP` |
| El gyro en reposo no da 0 | El robot se movió durante la calibración del arranque: pulsa BOOT con el robot quieto |
| VS Code marca errores (`Arduino.h` not found) | Elige el entorno de ese fichero en la barra de PlatformIO y *Rebuild IntelliSense Index* |
