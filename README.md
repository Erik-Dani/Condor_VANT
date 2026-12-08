# Cóndor – VANT

**Electrónica Digital III · Proyecto final**
Erik Danilo Chavaco Hurtado · María Angélica Osorio Rincón

Prototipo de avioneta radiocontrolada que mide su actitud, altitud, presión, temperatura, RPM del motor y tensión
de la batería durante el vuelo, y los transmite en tiempo real por LoRa (915 MHz) a una estación en tierra.
Allí se muestran en un panel de vuelo con instrumentos de cabina y se registran en CSV, como base para el monitoreo
agrícola y el análisis posterior de datos.

El control de vuelo usa un equipo comercial (Hotrc HT-10A / F-10A, 2,4 GHz) independiente de la telemetría.

## Idea inicial del proyecto

La idea inicial del proyecto consiste en desarrollar una aeronave tipo avión, llamada Cóndor – VANT, controlada mediante radiofrecuencia (RF), que además de permitir el control remoto de funciones básicas como: Despegue, vuelo y aterrizaje, cuente con diferentes sensores para obtener información sobre su estado durante la operación. El proyecto integra en una misma plataforma el control de vuelo, la adquisición de información mediante sensores y la transmisión inalámbrica de los datos hacia una estación terrestre.

El control de vuelo se resuelve con un sistema comercial de radiocontrol (transmisor y receptor a 2,4 GHz), que entrega directamente las señales de mando a los servos y al motor, de forma independiente al resto de la electrónica. Esto permite concentrar el desarrollo propio en la segunda parte del sistema: la adquisición y la transmisión de datos.

La aeronave cuenta con sensores para medir aceleración, velocidad angular, presión atmosférica (de la que se obtiene la altitud), distancia al suelo y tensión de la batería. Los sensores están conectados a un sistema electrónico encargado de adquirir sus señales; dependiendo de las características de cada uno, algunas señales requieren etapas de acondicionamiento, como adaptación de niveles o filtrado, antes de ser procesadas por el sistema digital. De esta manera, el proyecto permite trabajar directamente con las diferentes etapas involucradas en la adquisición de señales físicas.

Un microcontrolador es utilizado como unidad de adquisición a bordo. Este recibe la información de los sensores, arma los paquetes de datos y los transmite mediante un enlace de radiofrecuencia de largo alcance hacia una estación terrestre. En tierra, un segundo microcontrolador recibe esos paquetes, verifica su integridad y los entrega a una interfaz gráfica, donde se muestran las variables obtenidas: la altitud, la velocidad vertical, la aceleración y la tensión de la batería. Los datos válidos se registran además en un archivo, para conservar un historial de las pruebas realizadas.

El objetivo durante esta primera etapa no es realizar análisis avanzado de los datos ni implementar inteligencia artificial. Debido al tiempo y a la carga académica disponible, el alcance se concentra en lograr que la aeronave pueda censar diferentes variables y transmitirlas de forma confiable a una estación terrestre, además de contar con un control remoto robusto durante las pruebas.

## Motivación

La motivación del equipo para desarrollar este proyecto surge del interés por trabajar posteriormente en una plataforma aérea que pueda ser utilizada para monitorear cultivos en diferentes regiones de Colombia, especialmente en lugares donde el acceso terrestre es complicado debido a la topografía montañosa. La idea de fondo es que, en un proyecto futuro, una plataforma aérea más avanzada pueda recorrer diferentes zonas y recopilar información mediante sensores y cámaras. Estos datos podrían posteriormente ser utilizados para desarrollar herramientas de análisis y Machine Learning, con las que sea posible estudiar cultivos, identificar patrones, clasificar diferentes tipos de vegetación o detectar posibles enfermedades.

Sin embargo, desarrollar directamente una plataforma con todas estas capacidades tendría un alcance demasiado amplio para el tiempo disponible en el proyecto actual. Por esta razón, se decidió comenzar con un proyecto más concreto: un avión controlado por radiofrecuencia que permita adquirir y transmitir datos de forma confiable desde una plataforma aérea. La intención es que este proyecto sirva como una primera experiencia en la construcción de la infraestructura necesaria para recolectar información desde una aeronave, antes de sumarle la complejidad de una plataforma orientada específicamente a la agroindustria.

Aunque durante este semestre no se realiza el procesamiento avanzado de los datos ni la implementación de modelos de Machine Learning, la información recolectada y la experiencia obtenida en la integración del control de vuelo, la adquisición de sensores y la telemetría podrán servir como base para futuros proyectos orientados al monitoreo agrícola.

## Contenido del repositorio

| Carpeta | Contenido |
|---|---|
| [`firmware/`](firmware/) | Código en C para las dos Raspberry Pi Pico (TX a bordo y RX en tierra), documentado en Doxygen |
| [`estacion_base/`](estacion_base/) | `Panel_de_Vuelo.html`: interfaz gráfica de la estación base |
| [`binarios/`](binarios/) | `TX_Project.uf2` y `RX_Project.uf2` listos para cargar |
| [`hardware/`](hardware/) | Conexiones, acondicionamiento de señales y lista de materiales |
| [`docs/`](docs/) | Cumplimiento de requisitos y documentación Doxygen generada (`docs/doxygen/html/index.html`) |

## Diagrama de bloques del hardware

```mermaid
flowchart LR
  subgraph AVION["Aeronave"]
    BAT["LiPo 2S 7,4 V"] --> ESC["ESC + BEC 5 V"]
    ESC --> MOT["Motor A2212/5T 2450KV"]
    RXC["Receptor F-10A<br/>2,4 GHz"] -->|PWM| ESC
    RXC -->|PWM| SERVOS["5 servos"]
    ESC -->|5 V por el receptor| PICO_TX
    BAT -->|divisor 2k/1k → ADC0| PICO_TX
    GY91["GY-91<br/>IMU MPU9250 + BMP280"] -->|I2C0| PICO_TX["Raspberry Pi Pico TX"]
    AS["AS5600<br/>encoder del motor"] -->|I2C1| PICO_TX
    MOT -.->|imán en el eje| AS
    PICO_TX -->|SPI0 + DIO1| LORA_TX["LoRa LR30-A<br/>SX1262 · 915 MHz"]
  end
  HT["Transmisor HT-10A"] -.->|2,4 GHz| RXC
  LORA_TX -.->|LoRa 915 MHz · 10 Hz| LORA_RX
  subgraph TIERRA["Estación base"]
    LORA_RX["LoRa LR30-A"] -->|SPI0 + DIO1| PICO_RX["Raspberry Pi Pico RX"]
    PICO_RX -->|USB serial| PC["Computador<br/>Panel de vuelo (Chrome/Edge)"]
    PC --> CSV["Archivo CSV"]
  end
```

## Diagrama de flujo del firmware

### TX (a bordo)

```mermaid
flowchart TD
  A([Encendido]) --> B[Inicializar I2C, IMU, BMP280, AS5600, ADC y LoRa]
  B --> C[Calibrar giroscopio 1 s y fijar altura 0]
  C --> D[Habilitar IRQ: timer PWM 1 ms, DIO1 y botón]
  D --> E{¿Hay banderas?}
  E -- No --> W[__wfi: dormir hasta la próxima IRQ] --> E
  E -- tick1ms --> F[Leer encoder y sumar avance<br/>Leer IMU y batería, acumular<br/>Filtro complementario] --> E
  E -- timerTxStart --> G[Promedios, RPM, barómetro<br/>Escalar a enteros y calcular CRC-16<br/>Enviar trama por LoRa] --> E
  E -- dio1TxDone --> H[Fin de transmisión<br/>Reactivar IRQ de DIO1] --> E
  E -- botonError --> I[Programar 1 o 20 tramas corruptas<br/>para la prueba PR-01] --> E
  subgraph ISR["Rutinas de interrupción (solo levantan banderas)"]
    T[Timer PWM cada 1 ms] --> T1[tick1ms; cada 100 ms timerTxStart]
    R[DIO1: TxDone] --> R1[dio1TxDone]
    P[Botón GP12] --> P1[botonError]
  end
```

### RX (estación base)

```mermaid
flowchart TD
  A([Encendido]) --> B[Inicializar LoRa en recepción continua]
  B --> D[Habilitar IRQ de DIO1]
  D --> E{¿dio1RxDone?}
  E -- No --> W[__wfi] --> E
  E -- Sí --> F[Leer trama del SX1262]
  F --> G{¿32 bytes y CRC-16 correcto?}
  G -- Sí --> H[Enviar línea por USB al panel<br/>Parpadear LED] --> R[Reactivar IRQ de DIO1] --> E
  G -- No --> I[Descartar y sumar al contador desc] --> R
```

## Trama de telemetría (32 bytes, 10 Hz)

| Campo | Bytes | Unidad |
|---|---|---|
| Número de trama | 2 | — |
| Aceleración X, Y, Z (promedio) | 6 | mg |
| Velocidad angular X, Y, Z (promedio) | 6 | 0,1 °/s |
| Vector "arriba" filtrado X, Y, Z | 6 | × 10000 |
| Presión | 2 | 0,1 hPa |
| Temperatura | 2 | 0,01 °C |
| Altura relativa | 2 | cm |
| RPM del motor | 2 | RPM |
| Batería | 2 | mV |
| CRC-16/CCITT | 2 | — |

LoRa: 915 MHz, SF7, BW 125 kHz, CR 4/5, +22 dBm. Tiempo en el aire: 76 ms.

## Cómo usarlo

1. Cargar `binarios/TX_Project.uf2` en el Pico de a bordo y `binarios/RX_Project.uf2` en el de tierra
   (mantener BOOTSEL, conectar el USB y arrastrar el archivo a la unidad RPI-RP2).
2. Conectar las antenas antes de energizar.
3. Encender el TX con la aeronave **quieta** (calibra el giroscopio durante 1 s).
4. Conectar el RX al computador, abrir `estacion_base/Panel_de_Vuelo.html` en Chrome o Edge y pulsar **Conectar RX**.
5. Con la aeronave nivelada, pulsar **Nivelar**. **Descargar CSV** guarda los datos recibidos.

Prueba de descarte por CRC (PR-01): una pulsación corta del botón en GP12 corrompe 1 trama; una larga (> 1 s), 20.
El contador **Descartadas (CRC)** del panel debe subir exactamente esa cantidad.

## Resultados

Ver [`docs/requisitos.md`](docs/requisitos.md) para el estado de cada requisito y los resultados de las pruebas.

| Verificación | Resultado |
|---|---|
| CRC-16: valor de referencia `crc16("123456789")` | 0x29B1 (correcto) |
| CRC-16: errores de un bit detectados en la trama | 240 de 240 |
| Tiempo en el aire de la trama (32 bytes, SF7) | 76 ms < 100 ms |
| Error del roll con vibración simulada (por trama) | 22° una muestra · 2,9° promedio · **0,7° filtro complementario** |
| Medición de RPM (simulada) | Exacta de 0 a 30 900 RPM |
| Compilación TX y RX con `-Wall -Wextra` | Sin advertencias |
| Doxygen | Sin elementos sin documentar |

## Documentación del código

```
doxygen Doxyfile
```

Genera `docs/doxygen/html/index.html`.
