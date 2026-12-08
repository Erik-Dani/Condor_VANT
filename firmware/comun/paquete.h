/**
 * @file    paquete.h
 * @brief   Formato de la trama de telemetría que viaja por LoRa del TX al RX.
 *
 * La trama usa enteros escalados (en vez de float) para que mida 32 bytes:
 * con LoRa SF7 / BW 125 kHz tarda unos 76 ms en el aire y cabe en el periodo de 100 ms (10 Hz).
 * Los dos proyectos (TX y RX) incluyen este mismo archivo.
 *
 * @author  Erik Danilo Chavaco Hurtado, María Angélica Osorio Rincón
 * @date    2026-12
 */
#ifndef PAQUETE_H
#define PAQUETE_H

#include <stdint.h>

/**
 * @brief Trama de telemetría de Cóndor – VANT (32 bytes, sin relleno).
 *
 * El último campo es el CRC-16 de todos los bytes anteriores (ver crc16.h).
 */
typedef struct __attribute__((packed)) {
    uint16_t numero;          /**< Número de trama, para detectar pérdidas en el RX. */
    int16_t  ax_mg;           /**< Aceleración X promedio [mg] (1000 = 1 g). */
    int16_t  ay_mg;           /**< Aceleración Y promedio [mg]. */
    int16_t  az_mg;           /**< Aceleración Z promedio [mg]. */
    int16_t  gx_ddps;         /**< Velocidad angular X promedio [0,1 °/s]. */
    int16_t  gy_ddps;         /**< Velocidad angular Y promedio [0,1 °/s]. */
    int16_t  gz_ddps;         /**< Velocidad angular Z promedio [0,1 °/s]. */
    int16_t  vx;              /**< Vector "arriba" filtrado, componente X [× 10000]. */
    int16_t  vy;              /**< Vector "arriba" filtrado, componente Y [× 10000]. */
    int16_t  vz;              /**< Vector "arriba" filtrado, componente Z [× 10000]. */
    uint16_t presion_dhpa;    /**< Presión atmosférica [0,1 hPa]. */
    int16_t  temperatura_cc;  /**< Temperatura del barómetro [0,01 °C]. */
    int16_t  altura_cm;       /**< Altura relativa al punto de encendido [cm]. */
    uint16_t rpm;             /**< Velocidad del motor [RPM]. */
    uint16_t bateria_mv;      /**< Tensión de la batería LiPo [mV]. */
    uint16_t crc;             /**< CRC-16/CCITT de los 30 bytes anteriores. */
} paquete_t;

_Static_assert(sizeof(paquete_t) == 32, "paquete_t debe medir 32 bytes");

#endif // PAQUETE_H
