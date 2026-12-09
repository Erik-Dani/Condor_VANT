
# Firmware de Cóndor – VANT {#mainpage}

Firmware en C (Pico SDK 2.x) para dos Raspberry Pi Pico:

- **TX (a bordo):** lee la IMU y el barómetro del GY-91 y el encoder AS5600 del motor; filtra el roll y el pitch
  y transmite un paquete por LoRa (SX1262) cada 500 ms.
- **RX (estación base):** recibe el paquete y lo envía al computador por USB, donde lo muestra el panel de vuelo.

## Estructura

| Archivo | Contenido |
|---|---|
| `TX_Project/TX_Project.c` | Programa del TX: ISR, banderas, filtro complementario, RPM y envío del paquete |
| `TX_Project/sensores.c/.h` | GY-91 (IMU MPU9250/6500 + BMP280) y AS5600 por I2C; batería por el ADC0 (GP26) |
| `RX_Project/RX_Project.c` | Programa del RX para el panel de vuelo web: recepción y salida por USB |
| `RX_Project_LabVIEW/RX_Project_LabVIEW.c` | Programa del RX para LabVIEW (Tablero.vi): misma recepción, salida con el formato `$RPM:ddddd$a:ddd.db:ddd.dc:ddd.d$U:ddd.d$B:ddd.d` |
| `paquete.h` (en los dos) | Formato del paquete. Debe ser igual en TX y RX |
| `sx1262_driver.c/.h` (en los dos) | Driver del SX1262 por SPI (versión original, sin cambios en el código) |

## Arquitectura: interrupciones + polling

Las rutinas de interrupción **solo levantan banderas** en una unión `txFlags_t` / `rxFlags_t`.
El lazo principal revisa las banderas una por una (polling), hace el trabajo y las baja dentro de una
sección crítica (`save_and_disable_interrupts` / `restore_interrupts`). Sin banderas, la CPU duerme con `__wfi()`.

### TX

| IRQ | Bandera | Trabajo en el lazo principal |
|---|---|---|
| Timer PWM (GP2), cada 1 ms | `tick1ms` | Lee el encoder y suma los pasos que avanzó el eje |
| Timer PWM, cada 10 ms | `tick10ms` | Lee la IMU, quita el sesgo del giroscopio, acumula promedios y actualiza el filtro |
| Timer PWM, cada 100 ms | `tick100ms` | Promedios de la IMU, RPM, barómetro y batería |
| Timer PWM, cada 500 ms | `timerTxStart` | Envía el paquete por LoRa |
| GPIO DIO1 (GP22) | `dio1TxDone` | Cierra la transmisión y reactiva la IRQ de DIO1 |

### RX

| IRQ | Bandera | Trabajo en el lazo principal |
|---|---|---|
| GPIO DIO1 (GP22) | `dio1RxDone` | Lee el paquete del SX1262, lo imprime por USB y parpadea el LED |

Al reactivar la IRQ de DIO1 se revisa el nivel del pin: si quedó en alto (llegó otro evento mientras la IRQ
estaba apagada) se vuelve a levantar la bandera, para no perder el aviso.

## RX para LabVIEW

Usa el mismo TX. Por cada paquete envía una trama `$RPM:ddddd$a:ddd.db:ddd.dc:ddd.d$U:ddd.d$B:ddd.d` de
**48 bytes siempre**, con ceros a la izquierda, sin signo, sin espacios y sin salto de línea:

- `RPM`: RPM del motor (00000–99999).
- `a`, `b`, `c`: roll, pitch y yaw relativo en radianes de 000.0 a 006.3 (un ángulo negativo se envía como 2π − ángulo).
- `U`: altura relativa del barómetro en **cm** (000.0–999.9), en el lugar que ocupaba el ultrasonido. El RX la
  calcula con la presión; la altura 0 es el promedio de los primeros 4 paquetes (2 s).
- `B`: presión en hPa (000.0–999.9).

La IMU va girada 90° en el avión: X del avión = +Z del sensor, Y = +Y, Z (arriba) = −X del sensor.
El RX pasa el vector "arriba" y el giro a los ejes del avión antes de calcular los ángulos (`ejes_avion()`).

## Paquete de telemetría (58 bytes)

Ver `paquete_t` en `paquete.h`: número de paquete y valores `float` de aceleración [g], velocidad angular [°/s],
vector "arriba" filtrado, presión [hPa], temperatura [°C], altura [m], RPM y batería [V]
(divisor 2 kΩ / 1 kΩ en GP26: V_bat = V_pin × 3). Con LoRa SF7 / BW 125 kHz tarda unos
117 ms en el aire.

## Roll y pitch: filtrado contra la vibración del motor

1. Filtro pasa-bajos interno de la IMU a ~20 Hz.
2. Calibración del sesgo del giroscopio al encender (1 s, avión quieto).
3. Filtro complementario a 100 Hz sobre el vector "arriba": el giroscopio lo hace girar (suave) y el
   acelerómetro lo corrige un 2 % hacia la gravedad (sin deriva). Las muestras lejos de 1 g no se usan.
4. El panel calcula el roll y el pitch a partir de ese vector.

## RPM del motor (A2212/5T 2450KV)

El AS5600 entrega 4096 pasos por vuelta. Cada 1 ms se suma el avance del eje con signo (corrigiendo el salto de
4095 a 0), así el ruido del sensor con el motor quieto se cancela. Cada 100 ms: RPM = |pasos| / 4096 × 600, que es
proporcional a la velocidad de giro. Por debajo de 100 RPM se envía 0. Mide hasta unas 30 000 RPM
(el motor llega a ~20 600 RPM con 2S).

## Compilar

Abrir `TX_Project` o `RX_Project` en VS Code con la extensión Raspberry Pi Pico y compilar,
o desde la terminal:

```
cd TX_Project && mkdir build && cd build
cmake -G Ninja .. && ninja
```
