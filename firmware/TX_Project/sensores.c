/**
 * @file    sensores.c
 * @brief   Implementación de la lectura del GY-91, el AS5600 y la batería.
 *
 * @author  Erik Danilo Chavaco Hurtado, María Angélica Osorio Rincón
 * @date    2026-12
 */
#include <stdio.h>
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "hardware/adc.h"
#include "sensores.h"

/**
 * @brief Escribe un registro de 8 bits en un dispositivo I2C.
 * @param i2c    Bus (i2c0 o i2c1).
 * @param dir    Dirección I2C del dispositivo.
 * @param reg    Registro.
 * @param valor  Valor a escribir.
 */
static void escribir_reg(i2c_inst_t *i2c, uint8_t dir, uint8_t reg, uint8_t valor) {
    uint8_t buf[2] = { reg, valor };
    i2c_write_blocking(i2c, dir, buf, 2, false);
}

/**
 * @brief Lee varios registros seguidos de un dispositivo I2C.
 * @param i2c         Bus (i2c0 o i2c1).
 * @param dir         Dirección I2C del dispositivo.
 * @param reg         Primer registro.
 * @param[out] datos  Buffer de destino.
 * @param n           Número de bytes.
 */
static void leer_regs(i2c_inst_t *i2c, uint8_t dir, uint8_t reg, uint8_t *datos, int n) {
    i2c_write_blocking(i2c, dir, &reg, 1, true);   // Indica desde qué registro leer
    i2c_read_blocking(i2c, dir, datos, n, false);  // Lee n bytes seguidos
}

/** @name Constantes de calibración de fábrica del BMP280 */
/**@{*/
static uint16_t T1, P1;
static int16_t  T2, T3, P2, P3, P4, P5, P6, P7, P8, P9;
/**@}*/
static float presion_inicial = 0;   /**< Presión al encender, referencia de altura 0 m. */

/** @brief Lee las 12 constantes de calibración del BMP280 (registros 0x88 a 0x9F). */
static void baro_leer_calibracion(void) {
    uint8_t c[24];
    leer_regs(i2c0, BARO_ADDR, 0x88, c, 24);
    T1 = c[1] << 8 | c[0];   T2 = c[3] << 8 | c[2];   T3 = c[5] << 8 | c[4];
    P1 = c[7] << 8 | c[6];   P2 = c[9] << 8 | c[8];   P3 = c[11] << 8 | c[10];
    P4 = c[13] << 8 | c[12]; P5 = c[15] << 8 | c[14]; P6 = c[17] << 8 | c[16];
    P7 = c[19] << 8 | c[18]; P8 = c[21] << 8 | c[20]; P9 = c[23] << 8 | c[22];
}

void sensores_init(void) {
    // Bus I2C0 para el GY-91 y bus I2C1 para el AS5600, ambos a 400 kHz
    i2c_init(i2c0, 400000);
    gpio_set_function(GY91_SDA, GPIO_FUNC_I2C);
    gpio_set_function(GY91_SCL, GPIO_FUNC_I2C);
    i2c_init(i2c1, 400000);
    gpio_set_function(AS5600_SDA, GPIO_FUNC_I2C);
    gpio_set_function(AS5600_SCL, GPIO_FUNC_I2C);

    // IMU: 1000 muestras por segundo con filtro interno contra la vibración
    escribir_reg(i2c0, IMU_ADDR, 0x6B, 0x01);  // PWR_MGMT_1: sale de reposo
    escribir_reg(i2c0, IMU_ADDR, 0x19, 0x00);  // SMPLRT_DIV: 1000 muestras por segundo
    escribir_reg(i2c0, IMU_ADDR, 0x1A, 0x04);  // CONFIG: filtro del giroscopio ~20 Hz
    escribir_reg(i2c0, IMU_ADDR, 0x1B, 0x08);  // GYRO_CONFIG: ±500 °/s
    escribir_reg(i2c0, IMU_ADDR, 0x1C, 0x08);  // ACCEL_CONFIG: ±4 g
    escribir_reg(i2c0, IMU_ADDR, 0x1D, 0x04);  // ACCEL_CONFIG2: filtro del acelerómetro ~20 Hz

    // Barómetro: leer calibración y arrancar en modo continuo
    baro_leer_calibracion();
    escribir_reg(i2c0, BARO_ADDR, 0xF5, 0x10); // CONFIG: filtro x16
    escribir_reg(i2c0, BARO_ADDR, 0xF4, 0x57); // CTRL_MEAS: temp x2, presión x16, modo normal

    // AS5600: filtro interno en su modo más rápido para seguir el eje a altas RPM
    uint8_t conf[3] = { 0x07, 0x03, 0x00 };    // Registro CONF: SF = 11 (filtro 2x)
    i2c_write_blocking(i2c1, AS5600_ADDR, conf, 3, false);

    // ADC de la batería
    adc_init();
    adc_gpio_init(BAT_PIN);
    adc_select_input(0);                       // ADC0 = GP26

    // Verificación rápida: identificadores de los chips
    uint8_t id_imu = 0, id_baro = 0;
    leer_regs(i2c0, IMU_ADDR, 0x75, &id_imu, 1);
    leer_regs(i2c0, BARO_ADDR, 0xD0, &id_baro, 1);
    printf("IMU WHO_AM_I = 0x%02X (esperado 0x71 o 0x70)\n", id_imu);
    printf("Barometro ID = 0x%02X (esperado 0x58)\n", id_baro);
}

void imu_leer(float acel[3], float giro[3]) {
    // 14 bytes desde 0x3B: acel X,Y,Z | temperatura | giro X,Y,Z (16 bits cada uno)
    uint8_t d[14];
    leer_regs(i2c0, IMU_ADDR, 0x3B, d, 14);
    acel[0] = (int16_t)(d[0] << 8 | d[1]) / 8192.0f;    // ±4 g    -> 8192 cuentas por g
    acel[1] = (int16_t)(d[2] << 8 | d[3]) / 8192.0f;
    acel[2] = (int16_t)(d[4] << 8 | d[5]) / 8192.0f;
    giro[0] = (int16_t)(d[8] << 8 | d[9]) / 65.5f;      // ±500 °/s -> 65,5 cuentas por °/s
    giro[1] = (int16_t)(d[10] << 8 | d[11]) / 65.5f;
    giro[2] = (int16_t)(d[12] << 8 | d[13]) / 65.5f;
}

void baro_leer(float *presion_hpa, float *temperatura_c, float *altura_m) {
    // 6 bytes desde 0xF7: presión (20 bits) y temperatura (20 bits)
    uint8_t b[6];
    leer_regs(i2c0, BARO_ADDR, 0xF7, b, 6);
    int32_t adc_P = (b[0] << 12) | (b[1] << 4) | (b[2] >> 4);
    int32_t adc_T = (b[3] << 12) | (b[4] << 4) | (b[5] >> 4);

    // Fórmulas de compensación de la hoja de datos del BMP280 (versión en punto flotante)
    double v1 = (adc_T / 16384.0 - T1 / 1024.0) * T2;
    double v2 = (adc_T / 131072.0 - T1 / 8192.0) * (adc_T / 131072.0 - T1 / 8192.0) * T3;
    double t_fine = v1 + v2;
    *temperatura_c = t_fine / 5120.0;

    v1 = t_fine / 2.0 - 64000.0;
    v2 = v1 * v1 * P6 / 32768.0 + v1 * P5 * 2.0;
    v2 = v2 / 4.0 + P4 * 65536.0;
    v1 = (P3 * v1 * v1 / 524288.0 + P2 * v1) / 524288.0;
    v1 = (1.0 + v1 / 32768.0) * P1;
    double pa = 1048576.0 - adc_P;
    pa = (pa - v2 / 4096.0) * 6250.0 / v1;
    pa = pa + (P9 * pa * pa / 2147483648.0 + pa * P8 / 32768.0 + P7) / 16.0;
    *presion_hpa = pa / 100.0;

    // Altura relativa (fórmula barométrica): la primera lectura se toma como altura 0
    if (presion_inicial == 0) presion_inicial = *presion_hpa;
    *altura_m = 44330.0f * (1.0f - powf(*presion_hpa / presion_inicial, 0.1903f));
}

uint16_t encoder_leer(void) {
    // Ángulo de 12 bits en los registros 0x0E (4 bits altos) y 0x0F (8 bits bajos)
    uint8_t a[2];
    leer_regs(i2c1, AS5600_ADDR, 0x0E, a, 2);
    return (uint16_t)((a[0] & 0x0F) << 8 | a[1]);
}

uint16_t bateria_leer_adc(void) {
    return adc_read();
}
