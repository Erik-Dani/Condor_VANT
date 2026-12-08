/**
 * @file    RX_Project.c
 * @brief   Firmware de la estación base (RX) de Cóndor – VANT: recibe las tramas LoRa,
 *          verifica su CRC-16 y envía las válidas al computador por USB.
 *
 * Arquitectura: interrupciones (IRQ) + polling.
 *
 * | IRQ               | Bandera     | Trabajo en main                                             |
 * |-------------------|-------------|-------------------------------------------------------------|
 * | GPIO DIO1 (GP22)  | dio1RxDone  | Lee la trama, verifica el CRC, la imprime o la descarta     |
 *
 * Línea que se envía por USB por cada trama válida (la lee el panel de vuelo):
 * @code
 * [RX #12] a=(0.010, -0.020, 1.000) g | w=(0.3, -0.1, 0.2) deg/s | v=(0.0100, -0.0200, 0.9998) | P=851.8 hPa T=28.80 C h=0.76 m | rpm=12500 | bat=7.85 V | desc=0
 * @endcode
 * Por cada trama descartada (RF-06):
 * @code
 * [RX] Trama descartada: CRC no coincide | desc=1
 * @endcode
 *
 * @author  Erik Danilo Chavaco Hurtado, María Angélica Osorio Rincón
 * @date    2026-12
 */
#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>

#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/sync.h"

#include "sx1262_driver.h"
#include "paquete.h"
#include "crc16.h"

#define PIN_LED 25   /**< LED de la placa del Pico: cambia de estado con cada trama válida. */

/** @brief Registro de banderas de eventos: las levanta la ISR y las atiende el lazo principal. */
typedef union {
    uint8_t W;                       /**< Todas las banderas juntas (distinto de 0 = hay trabajo). */
    struct {
        bool dio1RxDone : 1;         /**< DIO1: llegó una trama. */
        uint8_t         : 7;         /**< Bits sin usar. */
    } B;                             /**< Acceso a cada bandera por nombre. */
} rxFlags_t;

static volatile rxFlags_t gFlags = { .W = 0 };   /**< Banderas de eventos pendientes. */

/**
 * @brief ISR de DIO1: el SX1262 recibió una trama (RxDone).
 * @param gpio    Pin que generó la interrupción.
 * @param events  Flancos detectados.
 */
void dio1Callback(uint gpio, uint32_t events) {
    if (gpio == PIN_DIO1 && (events & GPIO_IRQ_EDGE_RISE)) {
        gFlags.B.dio1RxDone = true;
        gpio_set_irq_enabled(PIN_DIO1, GPIO_IRQ_EDGE_RISE, false);   // Se reactiva en main
    }
}

/** @brief Habilita la IRQ de DIO1. */
static void interrupts_init(void) {
    gpio_set_irq_enabled_with_callback(PIN_DIO1, GPIO_IRQ_EDGE_RISE, true, dio1Callback);
}

/**
 * @brief Envía por USB una trama válida, convertida a unidades físicas.
 * @param p           Trama recibida.
 * @param descartadas Total de tramas descartadas hasta ahora.
 */
static void imprimir_trama(const paquete_t *p, uint32_t descartadas) {
    printf("[RX #%u] a=(%.3f, %.3f, %.3f) g | w=(%.1f, %.1f, %.1f) deg/s | v=(%.4f, %.4f, %.4f) | "
           "P=%.1f hPa T=%.2f C h=%.2f m | rpm=%u | bat=%.2f V | desc=%lu\n",
           p->numero,
           p->ax_mg / 1000.0f, p->ay_mg / 1000.0f, p->az_mg / 1000.0f,
           p->gx_ddps / 10.0f, p->gy_ddps / 10.0f, p->gz_ddps / 10.0f,
           p->vx / 10000.0f, p->vy / 10000.0f, p->vz / 10000.0f,
           p->presion_dhpa / 10.0f, p->temperatura_cc / 100.0f, p->altura_cm / 100.0f,
           p->rpm, p->bateria_mv / 1000.0f, (unsigned long)descartadas);
}

/**
 * @brief Programa principal del RX.
 *
 * Inicializa el LoRa en recepción continua y atiende la bandera de DIO1.
 * @return No retorna.
 */
int main(void) {
    stdio_init_all();
    sleep_ms(2000);   // Tiempo para abrir el monitor serial

    gpio_init(PIN_LED);
    gpio_set_dir(PIN_LED, GPIO_OUT);

    sx1262_hal_init();
    sx1262_init_lora_rx();
    interrupts_init();
    sx1262_start_rx_continuous();

    uint32_t descartadas = 0;   // Tramas con CRC incorrecto o tamaño inválido (RF-06)
    printf("RX listo, esperando tramas...\n");

    while (1) {
        while (gFlags.W) {   // Mientras haya algún evento pendiente

            // Llegó una trama por LoRa
            if (gFlags.B.dio1RxDone) {
                uint8_t largo = 0, inicio = 0;
                uint8_t buffer[255];

                sx1262_get_rx_buffer_status(&largo, &inicio);   // Tamaño y posición en la RAM del SX1262
                sx1262_read_buffer(inicio, buffer, largo);      // Copia la trama al Pico
                sx1262_clear_irq_status(SX126X_IRQ_ALL);        // Limpia las IRQ internas (DIO1 baja)

                paquete_t p;
                bool valida = false;
                if (largo == sizeof(paquete_t)) {
                    memcpy(&p, buffer, sizeof(paquete_t));
                    valida = (crc16(buffer, sizeof(paquete_t) - 2) == p.crc);   // RF-06
                }

                if (valida) {
                    imprimir_trama(&p, descartadas);
                    gpio_xor_mask(1u << PIN_LED);   // Parpadeo del LED
                } else {
                    descartadas++;
                    printf("[RX] Trama descartada: CRC no coincide | desc=%lu\n", (unsigned long)descartadas);
                }

                uint32_t status = save_and_disable_interrupts();
                gFlags.B.dio1RxDone = false;
                restore_interrupts(status);

                gpio_set_irq_enabled(PIN_DIO1, GPIO_IRQ_EDGE_RISE, true);   // Reactiva DIO1

                // Si llegó otra trama mientras la IRQ estaba apagada, su flanco se perdió y DIO1
                // quedó en alto: sin esta revisión el RX se quedaría esperando para siempre.
                if (gpio_get(PIN_DIO1)) {
                    gFlags.B.dio1RxDone = true;
                }
            }
        }

        __wfi();   // Duerme hasta la próxima interrupción
    }
}
