/**
 * @file    sensores.h
 * @brief   Lectura de los sensores de a bordo: GY-91 (IMU MPU9250/6500 + barómetro BMP280),
 *          encoder magnético AS5600 en el eje del motor y tensión de la batería por ADC.
 *
 * Todas las lecturas son por polling: el lazo principal las pide cuando lo indica su bandera.
 *
 * @author  Erik Danilo Chavaco Hurtado, María Angélica Osorio Rincón
 * @date    2026-12
 */
#ifndef SENSORES_H
#define SENSORES_H

#include <stdint.h>

/** @name GY-91 (IMU + barómetro) en el bus I2C0 */
/**@{*/
#define GY91_SDA     4     /**< GP4, pin físico 6. */
#define GY91_SCL     5     /**< GP5, pin físico 7. */
#define IMU_ADDR     0x68  /**< Dirección I2C de la IMU (SAO/SDO a GND). */
#define BARO_ADDR    0x76  /**< Dirección I2C del BMP280 (SAO/SDO a GND). */
/**@}*/

/** @name AS5600 (encoder del motor) en el bus I2C1 */
/**@{*/
#define AS5600_SDA   6     /**< GP6, pin físico 9. */
#define AS5600_SCL   7     /**< GP7, pin físico 10. */
#define AS5600_ADDR  0x36  /**< Dirección I2C fija del AS5600. */
/**@}*/

/** @name Medición de la batería */
/**@{*/
#define BAT_PIN      26    /**< GP26 = ADC0, pin físico 31. */
#define BAT_DIVISOR  3.0f  /**< Divisor 2 kΩ (arriba) / 1 kΩ (abajo): Vbat = Vadc × 3. */
/**@}*/

/**
 * @brief Configura los buses I2C, la IMU, el barómetro, el AS5600 y el ADC.
 *
 * Imprime por USB el WHO_AM_I de la IMU y el ID del barómetro para verificar la conexión.
 */
void sensores_init(void);

/**
 * @brief Lee una muestra de la IMU.
 * @param[out] acel  Aceleración en X, Y, Z [g].
 * @param[out] giro  Velocidad angular en X, Y, Z [°/s].
 */
void imu_leer(float acel[3], float giro[3]);

/**
 * @brief Lee el barómetro y calcula la altura relativa al punto de encendido.
 *
 * La primera llamada fija la presión de referencia (altura 0 m).
 * @param[out] presion_hpa    Presión [hPa].
 * @param[out] temperatura_c  Temperatura [°C].
 * @param[out] altura_m       Altura relativa [m].
 */
void baro_leer(float *presion_hpa, float *temperatura_c, float *altura_m);

/**
 * @brief  Lee el ángulo del eje del motor.
 * @return Ángulo crudo de 12 bits: 0..4095 equivale a 0..360°.
 */
uint16_t encoder_leer(void);

/**
 * @brief  Lee el ADC de la batería.
 * @return Valor crudo de 12 bits (0..4095 = 0..3,3 V en el pin).
 */
uint16_t bateria_leer_adc(void);

#endif // SENSORES_H
