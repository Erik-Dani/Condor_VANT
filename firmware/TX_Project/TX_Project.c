/**
 * @file TX_Project.c
 * @brief TX del Cóndor – VANT: lee la IMU, el barómetro, el encoder y la batería y envía un paquete por LoRa.
 *
 * Estructura IRQ + polling (igual que la versión original):
 * - Las ISR solo levantan banderas en @ref gFlags.
 * - main revisa las banderas una por una, hace el trabajo y las baja.
 * - Sin banderas pendientes, el Pico duerme con __wfi() hasta la siguiente IRQ.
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

#define PIN_PWM_TIMER   2      /**< Slice PWM usado como temporizador de 1 ms (GP2, sin conectar). */
#define MS_POR_IMU      10     /**< Cada 10 ms: leer la IMU y actualizar el filtro (100 Hz). */
#define MS_POR_LECTURA  100    /**< Cada 100 ms: barómetro, RPM y batería. */
#define MS_POR_ENVIO    500    /**< Cada 500 ms: enviar un paquete por LoRa. */
#define ALFA            0.98f  /**< Filtro complementario: 98 % giroscopio, 2 % acelerómetro. */
#define RPM_MINIMO      100.0f /**< Por debajo de este valor se envía 0 RPM (ruido con el motor quieto). */

/** @brief Banderas de eventos: las levantan las IRQ y las atiende main. */
typedef union {
    uint8_t W;                       /**< Todas las banderas juntas (distinto de 0 = hay trabajo). */
    struct {
        bool tick1ms      : 1;       /**< Timer: toca leer el encoder. */
        bool tick10ms     : 1;       /**< Timer: toca leer la IMU. */
        bool tick100ms    : 1;       /**< Timer: toca leer el barómetro y calcular las RPM. */
        bool timerTxStart : 1;       /**< Timer: toca transmitir un paquete. */
        bool dio1TxDone   : 1;       /**< DIO1: el LoRa terminó de transmitir. */
        uint8_t           : 3;       /**< Bits sin usar. */
    } B;                             /**< Acceso a cada bandera por nombre. */
} txFlags_t;

static volatile txFlags_t gFlags = { .W = 0 };   /**< Banderas de eventos pendientes. */
static volatile bool tx_in_progress = false;     /**< Hay una transmisión LoRa en curso. */

static paquete_t paquete;   /**< Últimos datos de los sensores. */

/**
 * @brief ISR de DIO1: el SX1262 terminó la transmisión (TxDone).
 * @param gpio    Pin que generó la interrupción.
 * @param events  Flancos detectados.
 */
void dio1Callback(uint gpio, uint32_t events) {
    if (gpio == PIN_DIO1 && (events & GPIO_IRQ_EDGE_RISE)) {
        gFlags.B.dio1TxDone = true;
        gpio_set_irq_enabled(PIN_DIO1, GPIO_IRQ_EDGE_RISE, false); // Se reactiva en main
    }
}

/** @brief ISR del timer PWM: se ejecuta cada 1 ms y levanta las banderas de cada tarea. */
void pwm_timer_isr(void) {
    static uint16_t ms = 0;
    pwm_clear_irq(pwm_gpio_to_slice_num(PIN_PWM_TIMER));

    gFlags.B.tick1ms = true;                  // Cada 1 ms: leer el encoder

    ms++;
    if (ms % MS_POR_IMU == 0) {               // Cada 10 ms: leer la IMU
        gFlags.B.tick10ms = true;
    }
    if (ms % MS_POR_LECTURA == 0) {           // Cada 100 ms: barómetro y RPM
        gFlags.B.tick100ms = true;
    }
    if (ms >= MS_POR_ENVIO) {                 // Cada 500 ms: transmitir
        ms = 0;
        if (!tx_in_progress) {
            gFlags.B.timerTxStart = true;
        }
    }
}

/**
 * @brief Filtro complementario sobre el vector "arriba" (contrario a la gravedad, en ejes del sensor).
 *
 * - El giroscopio lo hace girar con el avión: es suave y la vibración casi no lo afecta, pero se desvía.
 * - El acelerómetro lo corrige un 2 % hacia la gravedad: es ruidoso, pero no se desvía.
 *   Si mide lejos de 1 g (golpe o aceleración fuerte), esa muestra no se usa.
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

    // 2. Acelerómetro: corrige un 2 % hacia la gravedad, solo si mide cerca de 1 g
    float g = sqrtf(acel[0] * acel[0] + acel[1] * acel[1] + acel[2] * acel[2]);
    if (g > 0.8f && g < 1.2f) {
        for (int k = 0; k < 3; k++) arriba[k] = ALFA * arriba[k] + (1.0f - ALFA) * acel[k] / g;
    }

    // 3. Normalizar para que siga midiendo 1
    float n = sqrtf(arriba[0] * arriba[0] + arriba[1] * arriba[1] + arriba[2] * arriba[2]);
    if (n > 0.0f) {
        for (int k = 0; k < 3; k++) arriba[k] /= n;
    }
}

/** @brief Habilita la IRQ de DIO1 del LoRa. */
static void interrupts_init(void) {
    gpio_set_irq_enabled_with_callback(PIN_DIO1, GPIO_IRQ_EDGE_RISE, true, dio1Callback);
}

/** @brief Configura el slice PWM de GP2 como temporizador con IRQ cada 1 ms. */
static void timer_init_pwm(void) {
    gpio_set_function(PIN_PWM_TIMER, GPIO_FUNC_PWM);
    uint slice_num = pwm_gpio_to_slice_num(PIN_PWM_TIMER);
    pwm_set_clkdiv(slice_num, 250.0f);   // 125 MHz / 250 = 500 kHz (1 cuenta = 2 us)
    pwm_set_wrap(slice_num, 500);        // 500 x 2 us = 1 ms
    pwm_clear_irq(slice_num);
    pwm_set_irq_enabled(slice_num, true);
    irq_set_exclusive_handler(PWM_IRQ_WRAP, pwm_timer_isr);
    irq_set_enabled(PWM_IRQ_WRAP, true);
    pwm_set_enabled(slice_num, true);
}

/**
 * @brief Programa principal del TX.
 * @return No retorna.
 */
int main(void) {
    stdio_init_all();
    sleep_ms(2000);   // Tiempo para abrir el monitor serial

    sensores_init();                            // I2C, GY-91 y AS5600
    sx1262_hal_init();                          // GPIOs y SPI del LoRa
    sx1262_init_lora_tx(sizeof(paquete_t));     // LoRa 915 MHz, tamaño del paquete

    // Calibración del giroscopio: el avión debe estar QUIETO durante 1 s al encender
    float acel[3], giro[3];
    float sesgo[3] = { 0, 0, 0 };               // Error del giroscopio en reposo [°/s]
    float arriba[3] = { 0, 0, 0 };              // Dirección "hacia arriba" (sale del filtro)
    printf("Calibrando giroscopio: no mover el avion...\n");
    for (int i = 0; i < 100; i++) {
        imu_leer(acel, giro);
        for (int k = 0; k < 3; k++) { sesgo[k] += giro[k] / 100.0f; arriba[k] += acel[k]; }
        sleep_ms(10);
    }
    float n0 = sqrtf(arriba[0] * arriba[0] + arriba[1] * arriba[1] + arriba[2] * arriba[2]);
    if (n0 > 0.0f) {
        for (int k = 0; k < 3; k++) arriba[k] /= n0;
    } else {
        arriba[2] = 1.0f;                       // IMU sin datos: se asume avión nivelado
    }
    printf("Sesgo giroscopio = (%.2f, %.2f, %.2f) deg/s\n", sesgo[0], sesgo[1], sesgo[2]);

    interrupts_init();                          // IRQ de DIO1
    timer_init_pwm();                           // Timer de 1 ms

    uint16_t numero = 0;
    uint16_t angulo_anterior = encoder_leer();  // Última lectura del encoder (0..4095)
    int32_t pasos = 0;                          // Pasos que avanzó el eje en los últimos 100 ms
    float suma_a[3] = { 0 }, suma_g[3] = { 0 }; // Para promediar la IMU en cada paquete
    int muestras = 0;

    while (1) {
        while (gFlags.W) {   // Mientras haya algún evento pendiente

            // 1. Cada 1 ms: leer el encoder y sumar lo que avanzó el eje.
            //    El ruido del sensor (unos pocos pasos hacia adelante y hacia atrás) se cancela al sumar.
            if (gFlags.B.tick1ms) {
                uint16_t angulo = encoder_leer();
                int delta = (int)angulo - (int)angulo_anterior;
                if (delta > 2048)  delta -= 4096;   // Pasó de 0 a 4095 (giro hacia atrás)
                if (delta < -2048) delta += 4096;   // Pasó de 4095 a 0 (giro hacia adelante)
                pasos += delta;
                angulo_anterior = angulo;

                uint32_t status = save_and_disable_interrupts();
                gFlags.B.tick1ms = false;
                restore_interrupts(status);
            }

            // 2. Cada 10 ms: leer la IMU, quitar el sesgo del giroscopio y actualizar el filtro
            if (gFlags.B.tick10ms) {
                imu_leer(acel, giro);
                for (int k = 0; k < 3; k++) {
                    giro[k] -= sesgo[k];
                    suma_a[k] += acel[k];
                    suma_g[k] += giro[k];
                }
                muestras++;
                filtro_complementario(arriba, acel, giro, MS_POR_IMU / 1000.0f);

                uint32_t status = save_and_disable_interrupts();
                gFlags.B.tick10ms = false;
                restore_interrupts(status);
            }

            // 3. Cada 100 ms: promedios de la IMU, RPM y barómetro
            if (gFlags.B.tick100ms) {
                if (muestras > 0) {
                    paquete.ax = suma_a[0] / muestras; paquete.ay = suma_a[1] / muestras; paquete.az = suma_a[2] / muestras;
                    paquete.gx = suma_g[0] / muestras; paquete.gy = suma_g[1] / muestras; paquete.gz = suma_g[2] / muestras;
                }
                paquete.vx = arriba[0]; paquete.vy = arriba[1]; paquete.vz = arriba[2];
                for (int k = 0; k < 3; k++) { suma_a[k] = 0; suma_g[k] = 0; }
                muestras = 0;

                // RPM proporcionales al giro: 4096 pasos = 1 vuelta; en 100 ms -> x 600 = vueltas por minuto
                float rpm = fabsf((float)pasos) / 4096.0f * 600.0f;
                paquete.rpm = (rpm < RPM_MINIMO) ? 0.0f : rpm;
                pasos = 0;

                baro_leer(&paquete);
                paquete.bateria_v = bateria_leer();

                uint32_t status = save_and_disable_interrupts();
                gFlags.B.tick100ms = false;
                restore_interrupts(status);
            }

            // 4. Cada 500 ms: enviar el paquete por LoRa
            if (gFlags.B.timerTxStart) {
                tx_in_progress = true;
                paquete.numero = numero++;
                sx1262_send_packet((const uint8_t *)&paquete, sizeof(paquete_t));

                printf("[TX #%u] a=(%.2f, %.2f, %.2f) g | w=(%.1f, %.1f, %.1f) deg/s | v=(%.3f, %.3f, %.3f) | "
                       "P=%.2f hPa T=%.1f C h=%.2f m | rpm=%.0f | bat=%.2f V\n",
                       paquete.numero, paquete.ax, paquete.ay, paquete.az,
                       paquete.gx, paquete.gy, paquete.gz,
                       paquete.vx, paquete.vy, paquete.vz,
                       paquete.presion_hpa, paquete.temperatura_c, paquete.altura_m, paquete.rpm, paquete.bateria_v);

                uint32_t status = save_and_disable_interrupts();
                gFlags.B.timerTxStart = false;
                restore_interrupts(status);
            }

            // 5. DIO1 avisó que terminó la transmisión
            if (gFlags.B.dio1TxDone) {
                sx1262_finish_tx();   // Apaga TX y limpia la IRQ interna del SX1262

                uint32_t status = save_and_disable_interrupts();
                gFlags.B.dio1TxDone = false;
                tx_in_progress = false;
                restore_interrupts(status);

                gpio_set_irq_enabled(PIN_DIO1, GPIO_IRQ_EDGE_RISE, true); // Reactiva DIO1
                if (gpio_get(PIN_DIO1)) {             // Si DIO1 ya estaba en alto, su flanco se perdió
                    gFlags.B.dio1TxDone = true;
                }
            }
        }

        __wfi();   // Duerme hasta la próxima interrupción (timer o DIO1)
    }
}
