# Hardware de Cóndor – VANT

## TX (a bordo de la aeronave)

### Alimentación

El TX se alimenta con los 5 V del BEC del ESC, tomados de un canal libre del receptor F-10A.

| Desde | Hasta | Acondicionamiento |
|---|---|---|
| Hilo rojo del cable de servo (+5 V del BEC) | Ferrita L1 → **pin 39 (VSYS)** del Pico | 470 µF electrolítico + 100 nF cerámico entre VSYS y GND |
| Hilo café (GND) | **Pin 38 (GND)** del Pico | — |
| Hilo de señal | Sin conectar (aislado) | — |
| Pin 39 (riel de 5 V) | VIN del GY-91 y entrada del regulador AMS1117 (U1) | Ver cada módulo |
| Pin 40 (VBUS) | Sin conectar | — |

### Conexiones de señal

| Módulo | Pin del módulo | Pico (GPIO / pin físico) | Acondicionamiento |
|---|---|---|---|
| **GY-91** (IMU + barómetro) | VIN | Riel 5 V (pin 39) | 10 µF + 100 nF entre VIN y GND, en el módulo |
| | GND | GND (pin 38) | |
| | SDA | GP4 / pin 6 | Pull-up incluidas en el módulo |
| | SCL | GP5 / pin 7 | |
| | SAO/SDO | GND | Direcciones 0x68 (IMU) y 0x76 (barómetro) |
| | NCS, CSB | Pin 3V3 del propio GY-91 | Fija el modo I2C |
| **AS5600** (encoder del motor) | VCC | 3V3 (pin 36) | 1 µF + 100 nF entre VCC y GND, en el módulo |
| | GND | GND (pin 8) | |
| | SDA | GP6 / pin 9 | Pull-up 4,7 kΩ a 3V3 |
| | SCL | GP7 / pin 10 | Pull-up 4,7 kΩ a 3V3 |
| | DIR | GND | Sentido de conteo fijo |
| **LoRa LR30-A** (SX1262) | VCC | Salida de U1 (AMS1117-3.3) | U1: 10 µF + 100 nF en la entrada y en la salida. LoRa: 470 µF + 10 µF + 100 nF junto a VCC |
| | GND | GND (pin 23) | |
| | MISO / NSS / SCK / MOSI | GP16 / GP17 / GP18 / GP19 (pines 21 / 22 / 24 / 25) | Cables cortos (< 10 cm) |
| | BUSY / NRST / DIO1 | GP20 / GP21 / GP22 (pines 26 / 27 / 29) | |
| | TXEN / RXEN | GP14 / GP15 (pines 19 / 20) | |
| **Batería LiPo 2S** | + | GP26 = ADC0 / pin 31, por divisor | 2 kΩ (batería → GP26) y 1 kΩ (GP26 → GND): divide por 3 (8,4 V → 2,8 V) |
| **Botón de prueba** (PR-01) | Un terminal | GP12 / pin 16 | Pull-up interno; el otro terminal a GND |

GP2 queda sin conectar: su slice PWM se usa como temporizador interno de 1 ms.

### Protección contra vibración e interferencia

- Condensadores de desacople junto a cada módulo (ver tabla) y reserva de 470 µF en VSYS y en el LoRa.
- Ferrita en la línea de 5 V del BEC (ruido de los servos y del ESC).
- Vibración: atenuada por software (filtro interno de 20 Hz de la IMU, muestreo a 1 kHz con promedio y filtro complementario; filtro x16 del BMP280). No se implementaron soportes mecánicos antivibración.
- Imán del AS5600 pegado con epoxi, centrado sobre el eje, a 1–2 mm del chip.

## RX (estación base)

Se alimenta por el USB del computador. El LoRa solo recibe, así que se alimenta del 3V3 del Pico.

| Desde | Hasta | Acondicionamiento |
|---|---|---|
| 3V3 (pin 36) | VCC del LoRa | 470 µF + 10 µF + 100 nF junto a VCC |
| VSYS (pin 39) | — | 100 µF + 100 nF entre VSYS y GND |
| Señales del LoRa | Mismos pines que en el TX (GP14 a GP22) | — |

## Lista de materiales del prototipo

| Componente | Cant. | Uso |
|---|---|---|
| Raspberry Pi Pico | 2 | TX y RX |
| Módulo LoRa LR30-A (SX1262) + antena 915 MHz | 2 | Kit DX-LR30-900M22SP |
| GY-91 (MPU9250/6500 + BMP280) | 1 | IMU y barómetro |
| AS5600 con imán diametral | 1 | RPM del motor |
| Regulador AMS1117-3.3 | 1 | Alimentación del LoRa del TX |
| Condensadores 100 nF / 1 µF / 10 µF / 100 µF / 470 µF | 9 / 1 / 5 / 1 / 3 | Desacople y reserva |
| Resistencias 1 kΩ / 2 kΩ / 4,7 kΩ | 1 / 1 / 2 | Divisor de batería y pull-ups |
| Ferrita | 1 | Filtro del BEC |
| Pulsador | 1 | Prueba de descarte por CRC |
| Placa perforada, conectores JST, cable de silicona, epoxi | — | Montaje |
| Motor A2212/5T 2450KV + ESC, receptor F-10A, transmisor HT-10A, 5 servos | — | Aeronave (control comercial) |
