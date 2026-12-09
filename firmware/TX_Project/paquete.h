/**
 * @file paquete.h
 * @brief Datos que viajan por LoRa del TX al RX.
 *
 * Este archivo debe ser IGUAL en los proyectos TX y RX.
 */
#ifndef PAQUETE_H
#define PAQUETE_H

#include <stdint.h>

/** @brief Paquete de telemetría (58 bytes, sin relleno). */
typedef struct __attribute__((packed)) {
    uint16_t numero;          /**< Número de paquete (para ver si se pierden). */
    float ax, ay, az;         /**< Aceleración promedio [g]. */
    float gx, gy, gz;         /**< Velocidad angular promedio [°/s]. */
    float vx, vy, vz;         /**< Dirección "hacia arriba" del filtro complementario (para roll y pitch). */
    float presion_hpa;        /**< Presión [hPa]. */
    float temperatura_c;      /**< Temperatura [°C]. */
    float altura_m;           /**< Altura relativa al punto de encendido [m]. */
    float rpm;                /**< Velocidad del motor [RPM] (0 si está quieto). */
    float bateria_v;          /**< Tensión de la batería [V]. */
} paquete_t;

#endif
