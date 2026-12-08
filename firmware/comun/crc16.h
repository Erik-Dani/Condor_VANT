/**
 * @file    crc16.h
 * @brief   Cálculo del CRC-16/CCITT para verificar la integridad de las tramas (RF-03, RF-06).
 *
 * Parámetros: polinomio 0x1021, valor inicial 0xFFFF, sin reflexión, sin XOR final
 * (variante conocida como CRC-16/CCITT-FALSE). Valor de prueba: crc16("123456789") = 0x29B1.
 *
 * @author  Erik Danilo Chavaco Hurtado, María Angélica Osorio Rincón
 * @date    2026-12
 */
#ifndef CRC16_H
#define CRC16_H

#include <stdint.h>
#include <stddef.h>

/**
 * @brief  Calcula el CRC-16/CCITT de un bloque de bytes.
 * @param  datos  Puntero al primer byte.
 * @param  largo  Número de bytes.
 * @return CRC de 16 bits.
 */
uint16_t crc16(const uint8_t *datos, size_t largo);

#endif // CRC16_H
