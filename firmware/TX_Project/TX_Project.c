/**
 * @file    TX_Project.c
 * @brief   Firmware de a bordo (TX) de Cóndor – VANT: adquiere los sensores y transmite la telemetría por LoRa.
 *
 * Arquitectura: interrupciones (IRQ) + polling.
 * - Las ISR solo levantan banderas en @ref gFlags.
 * - El lazo principal revisa las banderas una por una, hace el trabajo y las baja en sección crítica.
 * - Sin banderas pendientes, el procesador duerme con __wfi() hasta la siguiente IRQ.
 *
 * | IRQ                         | Bandera        | Trabajo en main                                       |
 * |-----------------------------|----------------|-------------------------------------------------------|
 * | Timer PWM (GP2), cada 1 ms  | tick1ms        | Lee encoder, IMU y batería; actualiza el filtro       |
 * | Timer PWM, cada 100 ms      | timerTxStart   | Arma la trama con promedios, RPM y CRC; la transmite  |
 * | GPIO DIO1 (GP22)            | dio1TxDone     | Cierra la transmisión y reactiva la IRQ de DIO1       |
 * | GPIO botón (GP12)           | botonError     | Programa tramas corruptas para la prueba PR-01        |
 *
 * @author  Erik Danilo Chavaco Hurtado, María Angélica Osorio Rincón
 * @date    2026-12
 */
#include <stdio.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "pico/stdlib.h"
#include "hardware/irq.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "hardware/sync.h"

#include "sx1262_driver.h"
#include "sensores.h"
#include "paquete.h"
#include "crc16.h"

#define PIN_PWM_TIMER  2       /**< Slice PWM usado como temporizador de 1 ms (GP2, sin conectar). */
#define PIN_BOTON      12      /**< Botón de inyección de errores a GND (GP12, pin físico 16). */
#define MS_POR_ENVIO   100     /**< Periodo de transmisión: 100 ms = 10 tramas por segundo (RNF-01). */
#define ALFA           0.998f  /**< Filtro complementario: peso del giroscopio por muestra (constante de tiempo ≈ 0,5 s). */
#define SENTIDO_GIRO   1       /**< Poner -1 si con el motor girando las RPM salen en 0 o sin sentido. */
#define RPM_MINIMO     100     /**< Por debajo de este valor se envía 0 RPM (motor quieto). */

/** @brief Registro de banderas de eventos: las levantan las ISR y las atiende el lazo principal. */
typedef union {
    uint8_t W;                       /**< Todas las banderas juntas (distinto de 0 = hay trabajo). */
    struct {
        bool tick1ms      : 1;       /**< Timer: toca leer encoder, IMU y batería. */
        bool timerTxStart : 1;       /**< Timer: toca transmitir una trama. */
        bool dio1TxDone   : 1;       /**< DIO1: el LoRa terminó de transmitir. */
        bool botonError   : 1;       /**< Botón: se pidió inyectar tramas corruptas. */
        uint8_t           : 4;       /**< Bits sin usar. */
    } B;                             /**< Acceso a cada bandera por nombre. */
} txFlags_t;

static volatile txFlags_t gFlags = { .W = 0 };   /**< Banderas de eventos pendientes. */
static volatile bool tx_in_progress = false;     /**< Hay una transmisión LoRa en curso. */
static volatile uint32_t boton_bajada_us = 0;    /**< Momento en que se presionó el botón. */
static volatile uint8_t  boton_tramas = 0;       /**< Tramas a corromper pedidas por el botón (1 o 20). */

/**
 * @brief ISR de GPIO (el SDK usa una sola función para todos los pines).
 *
 * - DIO1 (flanco de subida): el SX1262 terminó la transmisión.
 * - Botón (flancos de bajada y subida): mide cuánto se mantuvo presionado.
 *   Corto = 1 trama corrupta; largo (más de 1 s) = 20 tramas corruptas.
 * @param gpio    Pin que generó la interrupción.
 * @param events  Flancos detectados.
 */
void gpio_callback(uint gpio, uint32_t events) {
    if (gpio == PIN_DIO1 && (events & GPIO_IRQ_EDGE_RISE)) {
        gFlags.B.dio1TxDone = true;
        gpio_set_irq_enabled(PIN_DIO1, GPIO_IRQ_EDGE_RISE, false);   // Se reactiva en main
    }
    if (gpio == PIN_BOTON) {
        if (events & GPIO_IRQ_EDGE_FALL) {
            boton_bajada_us = time_us_32();                          // Se presionó
        }
        if (events & GPIO_IRQ_EDGE_RISE) {
            uint32_t duracion = time_us_32() - boton_bajada_us;      // Se soltó
            if (duracion > 30000) {                                  // Ignora rebotes de menos de 30 ms
                boton_tramas = (duracion > 1000000) ? 20 : 1;
                gFlags.B.botonError = true;
            }
        }
    }
}

/**
 * @brief ISR del timer PWM: se ejecuta cada 1 ms.
 *
 * Levanta tick1ms en cada llamada y timerTxStart cada @ref MS_POR_ENVIO ms
 * (solo si no hay una transmisión en curso).
 */
void pwm_timer_isr(void) {
    static uint16_t ms = 0;
    pwm_clear_irq(pwm_gpio_to_slice_num(PIN_PWM_TIMER));

    gFlags.B.tick1ms = true;

    // Respaldo: si DIO1 no avisa el fin de la transmisión en 300 ms, se da por terminada
    static uint16_t espera_tx = 0;
    if (tx_in_progress) {
        if (++espera_tx >= 300) { gFlags.B.dio1TxDone = true; espera_tx = 0; }
    } else {
        espera_tx = 0;
    }

    ms++;
    if (ms >= MS_POR_ENVIO) {
        ms = 0;
        if (!tx_in_progress) {
            gFlags.B.timerTxStart = true;
        }
    }
}

/** @brief Habilita las IRQ de GPIO: DIO1 del LoRa y el botón de inyección de errores. */
static void interrupts_init(void) {
    gpio_init(PIN_BOTON);
    gpio_set_dir(PIN_BOTON, GPIO_IN);
    gpio_pull_up(PIN_BOTON);
    gpio_set_irq_enabled_with_callback(PIN_DIO1, GPIO_IRQ_EDGE_RISE, true, gpio_callback);
    gpio_set_irq_enabled(PIN_BOTON, GPIO_IRQ_EDGE_FALL | GPIO_IRQ_EDGE_RISE, true);
}

/** @brief Configura el slice PWM de GP2 como temporizador con IRQ cada 1 ms. */
static void timer_init_pwm(void) {
    gpio_set_function(PIN_PWM_TIMER, GPIO_FUNC_PWM);
    uint slice_num = pwm_gpio_to_slice_num(PIN_PWM_TIMER);
    pwm_set_clkdiv(slice_num, 250.0f);   // 125 MHz / 250 = 500 kHz (1 cuenta = 2 us)
    pwm_set_wrap(slice_num, 500);        // 500 cuentas x 2 us = 1 ms
    pwm_clear_irq(slice_num);
    pwm_set_irq_enabled(slice_num, true);
    irq_set_exclusive_handler(PWM_IRQ_WRAP, pwm_timer_isr);
    irq_set_enabled(PWM_IRQ_WRAP, true);
    pwm_set_enabled(slice_num, true);
}

/**
 * @brief Filtro complementario sobre el vector "arriba" (contrario a la gravedad, en ejes del sensor).
 *
 * - El giroscopio lo hace girar con el avión: es suave y la vibración casi no lo afecta, pero se desvía.
 * - El acelerómetro lo corrige poco a poco hacia la gravedad medida: es ruidoso, pero no se desvía.
 *   Si mide lejos de 1 g (golpe o aceleración fuerte), esa muestra no se usa para corregir.
 *
 * @param[in,out] arriba  Vector unitario "arriba"; se actualiza.
 * @param acel            Aceleración medida [g].
 * @param giro            Velocidad angular sin sesgo [°/s].
 * @param dt              Tiempo entre muestras [s].
 */
static void filtro_complementario(float arriba[3], const float acel[3], const float giro[3], float dt) {
    // 1. Giroscopio: el vector gira al contrario del avión -> dv = -(w x v) dt
    float wx = giro[0] * 0.0174533f, wy = giro[1] * 0.0174533f, wz = giro[2] * 0.0174533f; // °/s -> rad/s
    float vx = arriba[0], vy = arriba[1], vz = arriba[2];
    arriba[0] -= (wy * vz - wz * vy) * dt;
    arriba[1] -= (wz * vx - wx * vz) * dt;
    arriba[2] -= (wx * vy - wy * vx) * dt;

    // 2. Acelerómetro: corrige un poco hacia la gravedad, solo si mide cerca de 1 g
    float g = sqrtf(acel[0] * acel[0] + acel[1] * acel[1] + acel[2] * acel[2]);
    if (g > 0.8f && g < 1.2f) {
        for (int k = 0; k < 3; k++) arriba[k] = ALFA * arriba[k] + (1.0f - ALFA) * acel[k] / g;
    }

    // 3. Normalizar para que siga midiendo 1
    float n = sqrtf(arriba[0] * arriba[0] + arriba[1] * arriba[1] + arriba[2] * arriba[2]);
    for (int k = 0; k < 3; k++) arriba[k] /= n;
}

/**
 * @brief  Convierte un float a int16 redondeando y limitando al rango del tipo.
 * @param  x  Valor ya escalado.
 * @return Valor entre -32768 y 32767.
 */
static int16_t a_int16(float x) {
    if (x > 32767.0f) return 32767;
    if (x < -32768.0f) return -32768;
    return (int16_t)lroundf(x);
}

/**
 * @brief Programa principal del TX.
 *
 * 1. Inicializa sensores y LoRa.
 * 2. Calibra el giroscopio con el avión quieto (1 s) y fija la altura 0 (RF-08).
 * 3. Habilita las IRQ y entra al lazo de eventos (polling de banderas + __wfi).
 * @return No retorna.
 */
int main(void) {
    stdio_init_all();
    sleep_ms(2000);   // Tiempo para abrir el monitor serial

    sensores_init();
    sx1262_hal_init();
    sx1262_init_lora_tx(sizeof(paquete_t));

    // Calibración del giroscopio: el avión debe estar QUIETO durante 1 s al encender (RF-08)
    float acel[3], giro[3];
    float sesgo[3] = { 0, 0, 0 };               // Error del giroscopio en reposo [°/s]
    float arriba[3] = { 0, 0, 0 };              // Dirección "hacia arriba" (sale del filtro)
    printf("Calibrando giroscopio: no mover el avion...\n");
    for (int i = 0; i < 1000; i++) {
        imu_leer(acel, giro);
        for (int k = 0; k < 3; k++) { sesgo[k] += giro[k] / 1000.0f; arriba[k] += acel[k]; }
        sleep_ms(1);
    }
    float n0 = sqrtf(arriba[0] * arriba[0] + arriba[1] * arriba[1] + arriba[2] * arriba[2]);
    for (int k = 0; k < 3; k++) arriba[k] /= n0;
    float presion, temperatura, altura;
    baro_leer(&presion, &temperatura, &altura);  // Primera lectura = altura 0 m

    interrupts_init();
    timer_init_pwm();

    paquete_t paquete;
    uint16_t numero = 0;
    float suma_a[3] = { 0 }, suma_g[3] = { 0 }; // Sumas para promediar la IMU entre envíos
    uint32_t suma_bat = 0;                      // Suma de lecturas del ADC de la batería
    int muestras = 0;
    uint16_t angulo_anterior = encoder_leer();  // Última lectura del encoder (0..4095)
    int32_t pasos = 0;                          // Pasos que avanzó el motor desde el último envío
    uint8_t tramas_a_corromper = 0;             // Pendientes de la prueba PR-01

    while (1) {
        while (gFlags.W) {   // Mientras haya algún evento pendiente

            // 1. Cada 1 ms: encoder, IMU y batería
            if (gFlags.B.tick1ms) {
                // Encoder: cuánto avanzó el eje desde la lectura anterior.
                // "& 0x0FFF" deja el avance entre 0 y 4095 aunque el ángulo pase de 4095 a 0.
                // Un avance de 3584 o más es en realidad un pequeño retroceso (ruido con el motor
                // quieto): se resta, así el ruido hacia adelante y hacia atrás se cancela.
                uint16_t angulo = encoder_leer();
                int32_t avance = (SENTIDO_GIRO * ((int)angulo - (int)angulo_anterior)) & 0x0FFF;
                if (avance >= 3584) avance -= 4096;
                pasos += avance;
                angulo_anterior = angulo;

                // IMU: quitar el sesgo del giroscopio, acumular para el promedio y actualizar el filtro
                imu_leer(acel, giro);
                for (int k = 0; k < 3; k++) {
                    giro[k] -= sesgo[k];
                    suma_a[k] += acel[k];
                    suma_g[k] += giro[k];
                }
                filtro_complementario(arriba, acel, giro, 0.001f);

                suma_bat += bateria_leer_adc();
                muestras++;

                uint32_t status = save_and_disable_interrupts();
                gFlags.B.tick1ms = false;
                restore_interrupts(status);
            }

            // 2. Cada 100 ms: armar la trama con los promedios, calcular el CRC y transmitir
            if (gFlags.B.timerTxStart) {
                tx_in_progress = true;
                if (muestras == 0) muestras = 1;      // Evita dividir por cero

                paquete.numero  = numero++;
                paquete.ax_mg   = a_int16(suma_a[0] / muestras * 1000.0f);
                paquete.ay_mg   = a_int16(suma_a[1] / muestras * 1000.0f);
                paquete.az_mg   = a_int16(suma_a[2] / muestras * 1000.0f);
                paquete.gx_ddps = a_int16(suma_g[0] / muestras * 10.0f);
                paquete.gy_ddps = a_int16(suma_g[1] / muestras * 10.0f);
                paquete.gz_ddps = a_int16(suma_g[2] / muestras * 10.0f);
                paquete.vx = a_int16(arriba[0] * 10000.0f);
                paquete.vy = a_int16(arriba[1] * 10000.0f);
                paquete.vz = a_int16(arriba[2] * 10000.0f);

                // RPM: 4096 pasos = 1 vuelta; vueltas en 100 ms x (60000 / 100) = vueltas por minuto
                float rpm = pasos / 4096.0f * (60000.0f / MS_POR_ENVIO);
                if (rpm < RPM_MINIMO) rpm = 0;        // Ruido o motor quieto
                paquete.rpm = (rpm > 65535.0f) ? 65535 : (uint16_t)lroundf(rpm);

                // Batería: promedio del ADC -> voltios en el pin -> voltios de la batería
                float v_bat = (float)suma_bat / muestras * 3.3f / 4095.0f * BAT_DIVISOR;
                paquete.bateria_mv = (uint16_t)lroundf(v_bat * 1000.0f);

                baro_leer(&presion, &temperatura, &altura);
                paquete.presion_dhpa   = (uint16_t)lroundf(presion * 10.0f);
                paquete.temperatura_cc = a_int16(temperatura * 100.0f);
                paquete.altura_cm      = a_int16(altura * 100.0f);

                for (int k = 0; k < 3; k++) { suma_a[k] = 0; suma_g[k] = 0; }
                suma_bat = 0; muestras = 0; pasos = 0;

                // CRC-16 de los 30 bytes anteriores (RF-03)
                paquete.crc = crc16((const uint8_t *)&paquete, sizeof(paquete_t) - 2);

                // Prueba PR-01: cambiar un bit DESPUÉS de calcular el CRC, para que el RX la descarte
                if (tramas_a_corromper > 0) {
                    ((uint8_t *)&paquete)[4] ^= 0x01;
                    tramas_a_corromper--;
                    printf("[TX #%u] trama corrompida a proposito\n", paquete.numero);
                }

                sx1262_send_packet((const uint8_t *)&paquete, sizeof(paquete_t));
                printf("[TX #%u] rpm=%u bat=%.2fV\n", paquete.numero, paquete.rpm, v_bat);

                uint32_t status = save_and_disable_interrupts();
                gFlags.B.timerTxStart = false;
                restore_interrupts(status);
            }

            // 3. DIO1 avisó que terminó la transmisión
            if (gFlags.B.dio1TxDone) {
                sx1262_finish_tx();   // Apaga TX y limpia la IRQ interna del SX1262

                uint32_t status = save_and_disable_interrupts();
                gFlags.B.dio1TxDone = false;
                tx_in_progress = false;
                restore_interrupts(status);

                gpio_set_irq_enabled(PIN_DIO1, GPIO_IRQ_EDGE_RISE, true);   // Reactiva DIO1
                if (gpio_get(PIN_DIO1)) {   // Flanco perdido mientras la IRQ estaba apagada
                    gFlags.B.dio1TxDone = true;
                }
            }

            // 4. Botón: programar tramas corruptas (1 con pulsación corta, 20 con pulsación larga)
            if (gFlags.B.botonError) {
                tramas_a_corromper += boton_tramas;
                printf("Prueba PR-01: se corromperan %u tramas\n", boton_tramas);

                uint32_t status = save_and_disable_interrupts();
                gFlags.B.botonError = false;
                restore_interrupts(status);
            }
        }

        __wfi();   // Duerme hasta la próxima interrupción (timer, DIO1 o botón)
    }
}
