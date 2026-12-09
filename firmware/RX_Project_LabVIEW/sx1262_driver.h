/**
 * @file    sx1262_driver.h
 * @brief   Driver del transceptor LoRa SX1262 (módulo LR30-A del kit DX-LR30-900M22SP) por SPI0.
 *
 * Configura el radio en 915 MHz, SF7, BW 125 kHz, CR 4/5, preámbulo de 12 símbolos,
 * header explícito y CRC por hardware. DIO1 se usa como línea de interrupción
 * (TxDone en el TX, RxDone en el RX) y DIO2 controla el conmutador de antena.
 *
 * @author  Erik Danilo Chavaco Hurtado, María Angélica Osorio Rincón
 * @date    2026-12
 */
#ifndef SX1262_DRIVER_H
#define SX1262_DRIVER_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "pico/stdlib.h"
#include "hardware/spi.h"
#include "hardware/gpio.h"

// Pines de hardware
#define SPI_PORT    spi0  /**< Bus SPI usado por el módulo LoRa */
#define PIN_SCK     18  /**< Reloj SPI (GP18, pin físico 24) */
#define PIN_MOSI    19  /**< Datos Pico -> LoRa (GP19, pin físico 25) */
#define PIN_MISO    16  /**< Datos LoRa -> Pico (GP16, pin físico 21) */
#define PIN_NSS     17  /**< Chip Select (activo en bajo) */
#define PIN_BUSY    20  /**< Estado ocupado del chip */
#define PIN_RESET   21  /**< Reset físico */
#define PIN_DIO1    22  /**< Interrupción externa */
#define PIN_TXEN    14  /**< Habilita etapa TX */
#define PIN_RXEN    15  /**< Habilita etapa RX */

// Opcodes del SX1262
#define SX126X_CMD_SET_STANDBY           0x80  /**< Modo reposo/configuración */
#define SX126X_CMD_SET_PACKET_TYPE       0x8A  /**< Protocolo (LoRa/FSK) */
#define SX126X_CMD_SET_RF_FREQUENCY      0x86  /**< Frecuencia portadora */
#define SX126X_CMD_SET_PA_CONFIG         0x95  /**< Configura amplificador PA */
#define SX126X_CMD_SET_TX_PARAMS         0x8E  /**< Potencia y rampa TX */
#define SX126X_CMD_SET_BUFFER_BASE_ADDR  0x8F  /**< Dirección base en RAM */
#define SX126X_CMD_SET_MODULATION_PARAMS 0x8B  /**< Parámetros SF, BW y CR */
#define SX126X_CMD_SET_PACKET_PARAMS     0x8C  /**< Preámbulo, header, tamaño y CRC */
#define SX126X_CMD_SET_DIO_IRQ_PARAMS    0x08  /**< Enruta IRQs a pines DIO */
#define SX126X_CMD_GET_IRQ_STATUS        0x12  /**< Lee registro de IRQs */
#define SX126X_CMD_CLEAR_IRQ_STATUS      0x02  /**< Limpia registro de IRQs */
#define SX126X_CMD_WRITE_BUFFER          0x0E  /**< Escribe en RAM */
#define SX126X_CMD_READ_BUFFER           0x1E  /**< Lee de RAM */
#define SX126X_CMD_GET_RX_BUFFER_STATUS  0x13  /**< Tamaño y dirección de paquete RX */
#define SX126X_CMD_SET_TX                0x83  /**< Inicia transmisión */
#define SX126X_CMD_SET_RX                0x82  /**< Inicia recepción */
#define SX126X_CMD_CALIBRATE_IMAGE       0x98  /**< Calibra banda de frecuencia */
#define SX126X_CMD_SET_DIO2_AS_RF_SWITCH 0x9D  /**< Control de antena por DIO2 */

// Máscaras de interrupción del SX1262
#define SX126X_IRQ_TX_DONE    0x0001  /**< Envío completado */
#define SX126X_IRQ_RX_DONE    0x0002  /**< Paquete recibido */
#define SX126X_IRQ_CRC_ERROR  0x0040  /**< Error de CRC */
#define SX126X_IRQ_ALL        0xFFFF  /**< Todas las interrupciones */

// Prototipos de bajo nivel SPI y GPIOs
void sx1262_hal_init(void);  /**< Inicializa GPIOs y SPI */
bool sx1262_is_busy(void);  /**< Consulta pin BUSY */
void sx1262_reset(void);  /**< Reset físico del chip */
void sx1262_write_command(uint8_t opcode, const uint8_t *buffer, size_t size);  /**< Envía comando SPI */
void sx1262_write_buffer(uint8_t offset, const uint8_t *data, size_t length);  /**< Escribe en RAM */
void sx1262_read_buffer(uint8_t offset, uint8_t *buffer, size_t size);  /**< Lee de RAM */
void sx1262_get_rx_buffer_status(uint8_t *payload_len, uint8_t *start_ptr);  /**< Obtiene tamaño y puntero RX */
uint16_t sx1262_get_irq_status(void);  /**< Lee IRQs internas del chip */
void sx1262_clear_irq_status(uint16_t irq_mask);  /**< Limpia IRQs internas */

// Prototipos de alto nivel para TX y RX
void sx1262_init_lora_tx(uint8_t max_payload_len);  /**< Configura LoRa para TX */
void sx1262_send_packet(const uint8_t *data, uint8_t length);  /**< Carga datos y transmite */
void sx1262_finish_tx(void);  /**< Finaliza TX y limpia IRQ */

void sx1262_init_lora_rx(void);  /**< Configura LoRa para RX */
void sx1262_start_rx_continuous(void);  /**< Inicia escucha continua RX */

#endif  /**< SX1262_DRIVER_H */
