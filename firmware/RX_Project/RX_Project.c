/**
 * @file RX_Project.c
 * @brief RX del Cóndor – VANT: recibe los paquetes LoRa y los envía por USB al panel de vuelo.
 *
 * Estructura IRQ + polling (igual que la versión original):
 * - La ISR de DIO1 solo levanta una bandera en @ref gFlags.
 * - main la atiende, imprime el paquete y la baja.
 * - Sin banderas pendientes, el Pico duerme con __wfi() hasta la siguiente IRQ.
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

#define PIN_LED 25   /**< LED de la placa del Pico: cambia de estado con cada paquete. */

/** @brief Banderas de eventos: las levanta la IRQ y las atiende main. */
typedef union {
    uint8_t W;                       /**< Todas las banderas juntas. */
    struct {
        bool dio1RxDone : 1;         /**< DIO1: llegó un paquete. */
        uint8_t         : 7;         /**< Bits sin usar. */
    } B;                             /**< Acceso a cada bandera por nombre. */
} rxFlags_t;

static volatile rxFlags_t gFlags = { .W = 0 };   /**< Banderas de eventos pendientes. */

/**
 * @brief ISR de DIO1: avisa que llegó un paquete (RxDone).
 * @param gpio    Pin que generó la interrupción.
 * @param events  Flancos detectados.
 */
void dio1Callback(uint gpio, uint32_t events) {
    if (gpio == PIN_DIO1 && (events & GPIO_IRQ_EDGE_RISE)) {
        gFlags.B.dio1RxDone = true;
        gpio_set_irq_enabled(PIN_DIO1, GPIO_IRQ_EDGE_RISE, false); // Se reactiva en main
    }
}

/** @brief Habilita la IRQ de DIO1. */
static void interrupts_init(void) {
    gpio_set_irq_enabled_with_callback(PIN_DIO1, GPIO_IRQ_EDGE_RISE, true, dio1Callback);
}

/**
 * @brief Programa principal del RX.
 * @return No retorna.
 */
int main(void) {
    stdio_init_all();
    sleep_ms(2000);   // Tiempo para abrir el monitor serial

    gpio_init(PIN_LED);
    gpio_set_dir(PIN_LED, GPIO_OUT);

    sx1262_hal_init();             // GPIOs y SPI del LoRa
    sx1262_init_lora_rx();         // LoRa 915 MHz en modo recepción
    interrupts_init();             // IRQ de DIO1
    sx1262_start_rx_continuous();  // Escucha continua

    printf("RX listo, esperando paquetes...\n");

    while (1) {
        while (gFlags.W) {   // Mientras haya algún evento pendiente

            // Llegó un paquete por LoRa
            if (gFlags.B.dio1RxDone) {
                uint8_t largo = 0, inicio = 0;
                uint8_t buffer[255];

                sx1262_get_rx_buffer_status(&largo, &inicio);   // Tamaño y posición en la RAM del SX1262
                sx1262_read_buffer(inicio, buffer, largo);      // Copia el paquete al Pico
                sx1262_clear_irq_status(SX126X_IRQ_ALL);        // Limpia las IRQ internas (DIO1 baja)

                if (largo == sizeof(paquete_t)) {
                    paquete_t p;
                    memcpy(&p, buffer, sizeof(paquete_t));
                    printf("[RX #%u] a=(%.2f, %.2f, %.2f) g | w=(%.1f, %.1f, %.1f) deg/s | v=(%.3f, %.3f, %.3f) | "
                           "P=%.2f hPa T=%.1f C h=%.2f m | rpm=%.0f | bat=%.2f V\n",
                           p.numero, p.ax, p.ay, p.az, p.gx, p.gy, p.gz, p.vx, p.vy, p.vz,
                           p.presion_hpa, p.temperatura_c, p.altura_m, p.rpm, p.bateria_v);
                } else {
                    printf("[RX] Paquete de %u bytes con otro formato\n", largo);
                }
                gpio_xor_mask(1u << PIN_LED);   // Parpadeo del LED

                uint32_t status = save_and_disable_interrupts();
                gFlags.B.dio1RxDone = false;
                restore_interrupts(status);

                gpio_set_irq_enabled(PIN_DIO1, GPIO_IRQ_EDGE_RISE, true); // Reactiva DIO1
                if (gpio_get(PIN_DIO1)) {      // Llegó otro paquete mientras la IRQ estaba apagada
                    gFlags.B.dio1RxDone = true;
                }
            }
        }

        __wfi();   // Duerme hasta la próxima interrupción
    }
}
