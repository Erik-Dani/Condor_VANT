/**
 * @file sensores.h
 * @brief Lectura por polling (I2C) del GY-91 (IMU + barómetro) y del encoder AS5600.
 */
#ifndef SENSORES_H
#define SENSORES_H

#include "paquete.h"

// GY-91 (IMU + barómetro) por I2C0
#define GY91_SDA     4     /**< GP4, pin físico 6. */
#define GY91_SCL     5     /**< GP5, pin físico 7. */
#define IMU_ADDR     0x68  /**< Dirección I2C del MPU9250/6500. */
#define BARO_ADDR    0x76  /**< Dirección I2C del BMP280. */

// AS5600 (encoder) por I2C1
#define AS5600_SDA   6     /**< GP6, pin físico 9. */
#define AS5600_SCL   7     /**< GP7, pin físico 10. */
#define AS5600_ADDR  0x36  /**< Dirección I2C del AS5600. */

// Batería por divisor de tensión al ADC0
#define BAT_PIN      26    /**< GP26 = ADC0, pin físico 31. */
#define BAT_DIVISOR  3.0f  /**< Divisor 2 kΩ (arriba) / 1 kΩ (abajo): V_bat = V_pin x 3. */

/** @brief Configura los buses I2C, la IMU (filtro de 20 Hz) y el barómetro. */
void sensores_init(void);

/**
 * @brief Lee la IMU.
 * @param[out] acel Aceleración [g].
 * @param[out] giro Velocidad angular [°/s].
 */
void imu_leer(float acel[3], float giro[3]);

/**
 * @brief Lee presión, temperatura y altura relativa (la primera lectura es la altura 0).
 * @param[out] p Paquete donde se guardan los valores.
 */
void baro_leer(paquete_t *p);

/** @brief Ángulo crudo del AS5600: 0..4095 = 0..360°. */
uint16_t encoder_leer(void);

/**
 * @brief Tensión de la batería por el divisor 2 kΩ / 1 kΩ en GP26 (ADC0).
 * @return Tensión de la batería [V] (promedio de 16 lecturas).
 */
float bateria_leer(void);

#endif
