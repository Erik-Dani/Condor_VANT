# Cumplimiento de requisitos

Estados:
- **Implementado:** el firmware o el panel ya lo hace; falta registrar la medición de su prueba (PR-xx) en la demostración.
- **Verificado:** comprobado con una prueba (se indica cuál).
- **Modificado:** se cumple de otra forma que la propuesta; se indica por qué.
- **Retirado:** se eliminó, aplicando una simplificación prevista en la propuesta.
- **Comercial:** lo cumple el equipo HT-10A / F-10A; se verifica, no se diseña.
- **Por medir:** depende de ensayos con la aeronave completa.

> Completen la columna **Resultado medido** a medida que hagan cada prueba.

## Requisitos funcionales

| ID | Requisito | Estado | Cómo se cumple | Prueba | Resultado medido |
|---|---|---|---|---|---|
| RF-01 | Aceleración y velocidad angular en 3 ejes a 10 Hz | **Modificado** | GY-91 (MPU9250/6500) en lugar de MPU6050: muestreo a 100 Hz, promedio y envío cada 500 ms. WHO_AM_I = 0x71 o 0x70 (no 0x68) | PR-02 | |
| RF-02 | Altitud relativa con el BMP280 | Implementado | Fórmula barométrica sobre la presión compensada; referencia = presión al encender | PR-03 | Altura máxima en vuelo: 3 m. Error en reposo no medido |
| RF-03 | CRC-16 al final de cada trama | **Parcial** | En la versión final se usa solo el CRC que el propio LoRa (SX1262) agrega a cada paquete; no hay CRC-16 propio en el firmware | PR-01 | |
| RF-04 | PWM del F-10A según las palancas del HT-10A | Comercial | Receptor F-10A | PR-04 | |
| RF-05 | Mostrar altitud, velocidad vertical, aceleración, batería y tramas descartadas | **Modificado** | LabVIEW (Tablero.vi, trama fija de 48 bytes) y panel de vuelo web propio: altitud, velocidad vertical, aceleración, horizonte, giro, RPM y pérdida de paquetes | PR-06 | |
| RF-06 | Descartar tramas con CRC inválido y contarlas | **No implementado** | Se retiró en la versión final para mantener el firmware simple; el panel sí cuenta los paquetes perdidos por su número | PR-01 | |
| RF-07 | Failsafe del receptor | Comercial | Receptor F-10A | PR-05 | |
| RF-08 | Calibrar la IMU y fijar la altura 0 al encender | Implementado | 1 s de calibración del sesgo del giroscopio + presión de referencia | PR-02 | |
| RF-09 | Tensión de la batería en cada trama | Implementado | Divisor 2 kΩ / 1 kΩ hacia el ADC0 (GP26), promedio de 16 lecturas cada 100 ms. En las pruebas el divisor quedó en el 5 V del BEC (≈ 4,98 V) | PR-03 | ≈ 4,98 V (alimentación del BEC) |
| RF-10 | Distancia al suelo con el HC-SR04 | **Retirado** | Simplificación n.º 2 de la propuesta: alcance de ~4 m y la altura ya la mide el barómetro | — | — |
| RF-11 | Guardar cada trama válida en CSV con marca de tiempo | Implementado | Botón "Descargar CSV" del panel; las tramas descartadas no se guardan | PR-06 | |
| RF-12 (nuevo) | Medir las RPM del motor | Implementado | AS5600 en el eje del A2212/5T 2450KV, leído cada 1 ms; suma el avance con signo (el ruido se cancela); 0 bajo 100 RPM; mide hasta ~30 000 RPM | Nueva | |

## Requisitos no funcionales

| ID | Requisito | Estado | Cómo se cumple | Prueba | Resultado medido |
|---|---|---|---|---|---|
| RNF-01 | Una trama cada 100 ms (10 Hz) | **Modificado** | Timer de 1 ms; envío cada 500 ms (2 Hz). Paquete de 58 bytes = unos 117 ms en el aire (SF7, BW 125 kHz) | PR-06 | |
| RNF-02 | Electrónica a bordo ≤ 350 g | **Cumple** | Masa del avión 650 g con la telemetría y 530 g sin ella | PR-10 | 120 g |
| RNF-03 | Telemetría en banda distinta a 2,4 GHz | **Verificado (inspección)** | El firmware configura el SX1262 en 915 MHz | PR-11 | |
| RNF-04 | Pérdida de tramas < 2 % con el motor al 100 % | **Parcial** | El panel calcula la pérdida con el número de trama y la marca en ámbar si llega al 2 % | PR-07 | 1 – 3 % (el límite es 2 %) |
| RNF-05 | Pérdida < 2 % hasta 100 m | **Parcial** | Probado a 20 m: transmite con normalidad. 100 m sin probar | PR-08 | 20 m sin problemas |
| RNF-06 | Control sin failsafe hasta 100 m | Comercial | | PR-08 | |
| RNF-07 | Latencia del control ≤ 50 ms | Comercial | | PR-04 | |
| RNF-08 | Masa total ≤ 800 g | **Cumple** | Avión completo con batería y telemetría | PR-10 | 650 g |
| RNF-09 | Vuelo ≥ 5 min con tensión final ≥ 7,0 V | **No cumple** | El vuelo de prueba duró unos 5 s: el avión se estrelló y se partió el soporte de la hélice (hay video). Consumo de batería no medido | PR-10 | 5 s de vuelo; batería no medida |
| RNF-10 | Soportes antivibración: −30 % en la desviación de az | Parcial | No se implementaron los soportes antivibración; la vibración se atenúa por software: filtro interno de 20 Hz, promedio y filtro complementario. En simulación, el error del roll bajó de 22° a 0,7° | PR-09 | |
| RNF-11 | Desviación de la altitud ≤ 1 m con el motor al 80 % | Implementado | Filtro x16 del BMP280 | PR-09 | No medido |
| RNF-12 | Sin reinicios con el motor de 0 a 100 % | Implementado | Desacople en cada módulo, ferrita en el BEC, regulador propio para el LoRa | PR-07 | |

## Requisitos ambientales y normativos

| ID | Requisito | Estado | Cómo se cumple | Prueba |
|---|---|---|---|---|
| RA-01 a RA-04 | Temperatura, viento, lluvia, baterías en bolsa ignífuga | Lista de verificación | Procedimiento previo al vuelo | PR-12 |
| RN-01 | Banda de uso libre 915–928 MHz | **Verificado (inspección)** | 915 MHz configurado en el firmware | PR-11 |
| RN-02 | Potencia radiada dentro del límite | Por confirmar | +22 dBm (158 mW) configurados; comparar con el anexo de la Res. ANE 105 de 2020 | PR-11 |
| RN-03 | Línea de vista y altura ≤ 122 m | **Cumple** | Altura máxima alcanzada en vuelo: 3 m. El panel registra la altura máxima y la marca en ámbar sobre 122 m | PR-12 |
| RN-04 | Sin sobrevolar personas ni zonas restringidas | Lista de verificación | Visor Geográfico UAS + autorización de la universidad | PR-12 |
