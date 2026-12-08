# Firmware de Cóndor – VANT {#mainpage}

Firmware en C (Pico SDK 2.x) para dos Raspberry Pi Pico:

- **TX (a bordo):** lee la IMU y el barómetro del GY-91, el encoder AS5600 del motor y la tensión de la batería;
  filtra, arma una trama de 32 bytes con CRC-16 y la transmite por LoRa (SX1262) 10 veces por segundo.
- **RX (estación base):** recibe la trama, verifica el CRC-16, descarta las tramas corruptas y envía las válidas
  al computador por USB, donde las muestra el panel de vuelo.

## Estructura

| Carpeta / archivo | Contenido |
|---|---|
| `TX_Project/TX_Project.c` | Programa del TX: ISR, banderas, filtro complementario, armado y envío de la trama |
| `TX_Project/sensores.c/.h` | GY-91 (IMU + BMP280), AS5600 y ADC de la batería |
| `RX_Project/RX_Project.c` | Programa del RX: recepción, verificación del CRC y salida por USB |
| `comun/paquete.h` | Formato de la trama (compartido por TX y RX) |
| `comun/crc16.c/.h` | CRC-16/CCITT (compartido) |
| `comun/sx1262_driver.c/.h` | Driver del SX1262 por SPI (compartido) |

## Arquitectura: interrupciones + polling

Las rutinas de interrupción **solo levantan banderas** en una unión `txFlags_t` / `rxFlags_t`.
El lazo principal revisa las banderas una por una (polling), hace el trabajo y las baja dentro de una
sección crítica (`save_and_disable_interrupts` / `restore_interrupts`). Sin banderas, la CPU duerme con `__wfi()`.

### TX

| IRQ | Bandera | Trabajo en el lazo principal |
|---|---|---|
| Timer PWM (GP2), cada 1 ms | `tick1ms` | Lee encoder, IMU y batería; acumula promedios; actualiza el filtro complementario |
| Timer PWM, cada 100 ms | `timerTxStart` | Promedios, RPM, barómetro, escalado a enteros, CRC-16 y envío por LoRa |
| GPIO DIO1 (GP22) | `dio1TxDone` | Cierra la transmisión y reactiva la IRQ de DIO1 |
| GPIO botón (GP12) | `botonError` | Programa tramas corruptas para la prueba de descarte por CRC (PR-01) |

### RX

| IRQ | Bandera | Trabajo en el lazo principal |
|---|---|---|
| GPIO DIO1 (GP22) | `dio1RxDone` | Lee la trama, verifica el CRC-16 y la imprime o la descarta (contador) |

## Trama de telemetría (32 bytes)

Ver `paquete_t` en `paquete.h`. Enteros escalados: aceleración en mg, giro en 0,1 °/s, vector "arriba" × 10000,
presión en 0,1 hPa, temperatura en 0,01 °C, altura en cm, RPM y batería en mV. Los dos últimos bytes son el CRC-16
de los 30 anteriores. Con LoRa SF7 / BW 125 kHz tarda 76 ms en el aire.

## Filtrado contra la vibración del motor

1. Filtro pasa-bajos interno de la IMU a ~20 Hz.
2. Calibración del sesgo del giroscopio al encender (1 s, avión quieto).
3. Promedio de ~100 muestras por trama (IMU a 1 kHz).
4. Filtro complementario a 1 kHz sobre el vector "arriba": giroscopio (suave) + 0,2 % de acelerómetro por muestra (sin deriva).

## RPM del motor (A2212/5T 2450KV)

El AS5600 entrega 4096 pasos por vuelta. Cada 1 ms se suma el avance del eje, tomado módulo 4096 (`& 0x0FFF`).
Un avance de 3584 pasos o más se interpreta como un pequeño retroceso y se resta: así el ruido del sensor con el
motor quieto se cancela en lugar de acumularse. Se pueden medir hasta unas 52 000 RPM (el motor llega a ~20 600 RPM con 2S).
RPM = pasos / 4096 × (60000 / 100); por debajo de 100 RPM se envía 0.

## Compilar

Abrir `TX_Project` o `RX_Project` en VS Code con la extensión Raspberry Pi Pico y compilar,
o desde la terminal:

```
cd TX_Project && mkdir build && cd build
cmake -G Ninja .. && ninja
```
