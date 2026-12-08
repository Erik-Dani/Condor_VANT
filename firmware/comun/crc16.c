/**
 * @file    crc16.c
 * @brief   Implementación bit a bit del CRC-16/CCITT (polinomio 0x1021, inicio 0xFFFF).
 *
 * @author  Erik Danilo Chavaco Hurtado, María Angélica Osorio Rincón
 * @date    2026-12
 */
#include "crc16.h"

uint16_t crc16(const uint8_t *datos, size_t largo) {
    uint16_t crc = 0xFFFF;                       // Valor inicial
    for (size_t i = 0; i < largo; i++) {
        crc ^= (uint16_t)datos[i] << 8;          // Mete el byte en la parte alta
        for (int bit = 0; bit < 8; bit++) {      // Divide bit a bit por el polinomio
            if (crc & 0x8000) crc = (crc << 1) ^ 0x1021;
            else              crc = crc << 1;
        }
    }
    return crc;
}
