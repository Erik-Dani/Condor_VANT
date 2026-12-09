/**
 * @file RX_Project_LabVIEW.c
 * @brief RX del Cóndor – VANT para la interfaz de LabVIEW (Tablero.vi).
 *
 * Recibe los mismos paquetes LoRa que el RX del panel web y, por cada uno, envía por USB una línea con
 * el formato que entiende Tablero.vi:
 *
 *     $RPM:ddddd$a:ddd.db:ddd.dc:ddd.d$U:ddd.d$B:ddd.d
 *
 * Cada línea mide siempre 48 bytes: los números van con ceros a la izquierda, sin signo, sin espacios y
 * sin salto de línea.
 *
 * | Marca  | Dato                                                           |
 * |--------|----------------------------------------------------------------|
 * | `RPM:` | RPM del motor, 00000 a 99999                                   |
 * | `a:`   | Roll [rad], 000.0 a 006.3 (negativo -> 2π - ángulo: -0.2 rad = 006.1) |
 * | `b:`   | Pitch [rad], 000.0 a 006.3 (igual que el roll)                 |
 * | `c:`   | Yaw relativo [rad], 000.0 a 006.3 (giroscopio integrado)       |
 * | `U:`   | Altura relativa [m], 000.0 a 999.9 (barómetro; negativa = 000.0) |
 * | `B:`   | Presión [hPa], 000.0 a 999.9                                   |
 *
 * Estructura IRQ + polling, igual que la versión original.
 */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/sync.h"

#include "sx1262_driver.h"
#include "paquete.h"

#define PIN_LED                 25   /**< LED de la placa: cambia de estado con cada paquete. */
#define PAQUETES_NIVELACION     4    /**< Paquetes que se promedian al inicio para definir "nivelado" (2 s). */
#define INTERCAMBIAR_ROLL_PITCH 1    /**< 1: roll y pitch se cruzan por la forma en que va montada la IMU. */
#define SEG_POR_PAQUETE         0.5f /**< El TX envía un paquete cada 500 ms. */
#define LARGO_TRAMA             48   /**< Bytes de cada trama: siempre los mismos. */
#define GRAD_A_RAD              0.01745329f /**< π / 180: convierte grados a radianes. */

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
 * @brief Gira el vector v con la rotación que lleva la dirección "arriba" de referencia al eje Z
 *        (fórmula de Rodrigues). Así el avión en la posición del encendido queda con roll = pitch = 0
 *        aunque la IMU esté montada inclinada.
 * @param ref    "Arriba" de referencia (unitario), medido con el avión nivelado.
 * @param[in,out] v  Vector a girar.
 */
static void nivelar(const float ref[3], float v[3]) {
    float kx = ref[1], ky = -ref[0];            // Eje de giro: ref x Z
    float s = sqrtf(kx * kx + ky * ky);         // sin(ángulo)
    float c = ref[2];                           // cos(ángulo)
    if (s < 1e-6f) return;                      // Ya estaba alineado con Z
    kx /= s; ky /= s;
    float x = v[0], y = v[1], z = v[2];
    float kv = kx * x + ky * y;                 // k · v (k no tiene componente Z)
    v[0] = x * c + ( ky * z) * s + kx * kv * (1.0f - c);
    v[1] = y * c + (-kx * z) * s + ky * kv * (1.0f - c);
    v[2] = z * c + (kx * y - ky * x) * s;
}

/**
 * @brief Lleva un ángulo a 0..359.9 (sin signo): -10° pasa a 350°.
 * @param ang Ángulo [°].
 * @return Ángulo entre 0 y 359.9.
 */
static float angulo_0_360(float ang) {
    ang = fmodf(ang, 360.0f);
    if (ang < 0.0f) ang += 360.0f;
    if (ang >= 359.95f) ang = 0.0f;   // Para que al redondear no quede 360.0
    return ang;
}

/**
 * @brief Limita un valor a 0..999.9 para que siempre ocupe 5 caracteres (ddd.d).
 * @param x Valor.
 * @return Valor entre 0 y 999.9.
 */
static float limitar_ddd_d(float x) {
    if (!(x > 0.0f)) return 0.0f;     // Negativo o NaN -> 0
    if (x > 999.9f)  return 999.9f;
    return x;
}

/**
 * @brief Programa principal del RX para LabVIEW.
 * @return No retorna.
 */
int main(void) {
    stdio_init_all();

    gpio_init(PIN_LED);
    gpio_set_dir(PIN_LED, GPIO_OUT);

    sx1262_hal_init();             // GPIOs y SPI del LoRa
    sx1262_init_lora_rx();         // LoRa 915 MHz en modo recepción
    interrupts_init();             // IRQ de DIO1
    sx1262_start_rx_continuous();  // Escucha continua

    float ref[3] = { 0, 0, 0 };    // Dirección "arriba" con el avión nivelado (promedio de los primeros paquetes)
    int   n_ref = 0;
    float yaw = 0.0f;              // Rumbo relativo al encendido [°]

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

                    float v[3] = { p.vx, p.vy, p.vz };   // "Arriba" filtrado por el TX
                    float w[3] = { p.gx, p.gy, p.gz };   // Velocidad angular [°/s]

                    // Primeros paquetes: el avión está quieto y nivelado -> se toma como referencia
                    if (n_ref < PAQUETES_NIVELACION) {
                        for (int k = 0; k < 3; k++) ref[k] += v[k];
                        n_ref++;
                        if (n_ref == PAQUETES_NIVELACION) {
                            float n = sqrtf(ref[0] * ref[0] + ref[1] * ref[1] + ref[2] * ref[2]);
                            if (n > 0.0f) { for (int k = 0; k < 3; k++) ref[k] /= n; }
                            else          { ref[2] = 1.0f; }
                        }
                    } else {
                        nivelar(ref, v);
                        nivelar(ref, w);
                    }

                    // Roll y pitch a partir de la dirección "arriba"
                    float roll  = atan2f(v[1], v[2]) * 57.29578f;
                    float pitch = atan2f(-v[0], sqrtf(v[1] * v[1] + v[2] * v[2])) * 57.29578f;
#if INTERCAMBIAR_ROLL_PITCH
                    float t = roll; roll = pitch; pitch = t;
#endif

                    // Yaw: se integra el giro alrededor de la vertical (sin magnetómetro, se desvía con el tiempo)
                    if (n_ref >= PAQUETES_NIVELACION) {
                        yaw += w[2] * SEG_POR_PAQUETE;
                        yaw = angulo_0_360(yaw);
                    }

                    int rpm = (int)lroundf(p.rpm);
                    if (rpm > 99999) rpm = 99999;
                    if (rpm < 0)     rpm = 0;

                    // Formato de Tablero.vi: $RPM:ddddd$a:ddd.db:ddd.dc:ddd.d$U:ddd.d$B:ddd.d
                    // Ángulos en radianes (0 a 2π). %05.1f = 5 caracteres con ceros a la izquierda
                    // (ej. 1.57 -> 001.6). Siempre 48 bytes.
                    char trama[LARGO_TRAMA + 1];
                    int n = snprintf(trama, sizeof(trama), "$RPM:%05d$a:%05.1fb:%05.1fc:%05.1f$U:%05.1f$B:%05.1f",
                                     rpm,
                                     angulo_0_360(roll) * GRAD_A_RAD,
                                     angulo_0_360(pitch) * GRAD_A_RAD,
                                     angulo_0_360(yaw) * GRAD_A_RAD,
                                     limitar_ddd_d(p.altura_m), limitar_ddd_d(p.presion_hpa));
                    if (n == LARGO_TRAMA) {
                        stdio_put_string(trama, LARGO_TRAMA, false, false);   // Sin salto de línea ni \r
                        stdio_flush();
                    }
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
