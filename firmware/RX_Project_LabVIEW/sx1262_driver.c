/**
 * @file    sx1262_driver.c
 * @brief   Implementación del driver del SX1262: capa de bajo nivel (SPI, BUSY, RESET)
 *          y configuración de alto nivel para transmisión y recepción LoRa.
 *
 * @author  Erik Danilo Chavaco Hurtado, María Angélica Osorio Rincón
 * @date    2026-12
 */
#include "sx1262_driver.h"

// Consulta si el módem LoRa está procesando órdenes (BUSY == 1)
bool sx1262_is_busy(void) {
    return (gpio_get(PIN_BUSY) == 1);
}

// Permite seleccionar el chip (Es activo en bajo: 0 = activo, 1 = reposo)
static inline void sx1262_select(bool select) {
    gpio_put(PIN_NSS, select ? 0 : 1);
}

// Bloquea la ejecución hasta que el pin BUSY baje a 0 (cuando no esté ocupado)
static inline void sx1262_wait_busy(void) {
    while (sx1262_is_busy()) {
        tight_loop_contents();
    }
}

// Inicialización de GPIOs y bus SPI0
void sx1262_hal_init(void) {
    // Inicializar NSS, configurarlo como salida y ponerle valor de 1 (deseleccionado)
    gpio_init(PIN_NSS);   gpio_set_dir(PIN_NSS, GPIO_OUT);   gpio_put(PIN_NSS, 1);
    // Inicializar RESET y configurarlo como salida
    gpio_init(PIN_RESET); gpio_set_dir(PIN_RESET, GPIO_OUT);
    // Inicializar TXEN, configurarlo como salida y con valor de 0 (apagado)
    gpio_init(PIN_TXEN);  gpio_set_dir(PIN_TXEN, GPIO_OUT);  gpio_put(PIN_TXEN, 0);
    // Inicializar RXEN, configurarlo como salida y con valor de 0 (apagado)
    gpio_init(PIN_RXEN);  gpio_set_dir(PIN_RXEN, GPIO_OUT);  gpio_put(PIN_RXEN, 0);
    // Inicializar BUSY y configurarlo como entrada
    gpio_init(PIN_BUSY);  gpio_set_dir(PIN_BUSY, GPIO_IN);
    // Inicializar DIO1 y configurarlo como entrada
    gpio_init(PIN_DIO1);  gpio_set_dir(PIN_DIO1, GPIO_IN);

    // Configurar frecuencia del puerto SPI en 2 MHz
    spi_init(SPI_PORT, 2 * 1000 * 1000);

    // Establecer el formato del puerto SPI (8 bits, CPOL 0, CPHA 0, MSB First para modo 0)
    spi_set_format(SPI_PORT, 8, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);

    // Configurar pines SCK, MOSI y MISO en función SPI
    gpio_set_function(PIN_SCK, GPIO_FUNC_SPI);
    gpio_set_function(PIN_MOSI, GPIO_FUNC_SPI);
    gpio_set_function(PIN_MISO, GPIO_FUNC_SPI);
}

// Reset físico por hardware: 
// Reset en 0 por 10 ms, luego Reset en 1 y espera 20 ms
// Espera hasta que BUSY esté desocupado (baje a 0)
void sx1262_reset(void) {
    gpio_put(PIN_RESET, 0);
    sleep_ms(10);
    gpio_put(PIN_RESET, 1);
    sleep_ms(20);
    sx1262_wait_busy();
}

// Envío de comandos SPI al chip SX1262
void sx1262_write_command(uint8_t opcode, const uint8_t *buffer, size_t size) {
    sx1262_wait_busy();   // Espera que BUSY se desocupe
    sx1262_select(true);  // Pone NSS en 0 para iniciar trama
    spi_write_blocking(SPI_PORT, &opcode, 1);  // Escribe el opcode en el puerto SPI
    if (size > 0 && buffer != NULL) {          // Verifica si el comando lleva parámetros
        spi_write_blocking(SPI_PORT, buffer, size); // Escribe los parámetros en el puerto SPI
    }
    sx1262_select(false); // Pone NSS en 1 para cerrar trama y ejecutar comando
}

// Escritura en la memoria RAM interna del módulo
void sx1262_write_buffer(uint8_t offset, const uint8_t *data, size_t length) {
    sx1262_wait_busy();  // Espera que BUSY se desocupe
    sx1262_select(true); // NSS en 0
    uint8_t cmd[2] = { SX126X_CMD_WRITE_BUFFER, offset }; // Comando escribir + dirección inicial en RAM
    spi_write_blocking(SPI_PORT, cmd, 2);     // Escribe comando y dirección en SPI
    spi_write_blocking(SPI_PORT, data, length); // Escribe los datos del mensaje en SPI
    sx1262_select(false); // NSS en 1
}

// Lectura del búfer RAM del SX1262
void sx1262_read_buffer(uint8_t offset, uint8_t *buffer, size_t size) {
    sx1262_wait_busy();   // Espera que BUSY se desocupe
    sx1262_select(true);  // NSS en 0
    uint8_t dummy = 0x00; // Byte de espera para que el chip prepare el dato interno
    uint8_t cmd[2] = { SX126X_CMD_READ_BUFFER, offset }; // Comando leer + dirección inicial en RAM
    spi_write_blocking(SPI_PORT, cmd, 2);      // Escribe comando y dirección en SPI
    spi_write_blocking(SPI_PORT, &dummy, 1);   // Envía el byte dummy de sincronización
    spi_read_blocking(SPI_PORT, 0x00, buffer, size); // Lee los datos de la RAM (enviando 0x00 por MOSI)
    sx1262_select(false); // NSS en 1
}

// Obtener longitud y puntero de inicio del paquete recibido en RAM
void sx1262_get_rx_buffer_status(uint8_t *payload_len, uint8_t *start_ptr) {
    sx1262_wait_busy();   // Espera que BUSY se desocupe
    sx1262_select(true);  // NSS en 0
    uint8_t cmd = SX126X_CMD_GET_RX_BUFFER_STATUS; // Comando para consultar estado del buffer RX
    uint8_t dummy = 0x00;         // Byte de espera obligatorio antes de leer respuesta
    uint8_t rx_status[2] = { 0 }; // Arreglo para guardar los 2 bytes de respuesta del chip

    spi_write_blocking(SPI_PORT, &cmd, 1);   // Escribe comando en SPI
    spi_write_blocking(SPI_PORT, &dummy, 1); // Escribe byte dummy en SPI
    spi_read_blocking(SPI_PORT, 0x00, rx_status, 2); // Lee los 2 bytes de estado desde el chip
    sx1262_select(false); // NSS en 1

    *payload_len = rx_status[0]; // Guarda el tamaño en bytes del paquete recibido
    *start_ptr = rx_status[1];   // Guarda la dirección de RAM donde empieza el paquete
}

// Lee el registro interno de interrupciones del SX1262
uint16_t sx1262_get_irq_status(void) {
    sx1262_wait_busy();  // Espera que BUSY se desocupe
    sx1262_select(true); // NSS en 0
    uint8_t cmd = SX126X_CMD_GET_IRQ_STATUS; // Comando para consultar estado de las IRQs
    uint8_t buf[3] = { 0 }; // Buffer de 3 bytes: [0]=Status chip, [1]=IRQ parte alta, [2]=IRQ parte baja

    spi_write_blocking(SPI_PORT, &cmd, 1);     // Escribe comando en SPI
    spi_read_blocking(SPI_PORT, 0x00, buf, 3); // Lee los 3 bytes de respuesta por SPI
    sx1262_select(false); // NSS en 1

    return ((uint16_t)buf[1] << 8) | buf[2]; // Une los bytes alto y bajo en un entero de 16 bits
}

// Limpia las banderas de interrupción internas del SX1262
void sx1262_clear_irq_status(uint16_t irq_mask) {
    uint8_t clear_irq[2] = {
        (uint8_t)((irq_mask >> 8) & 0xFF), // Byte alto de la máscara de interrupciones a limpiar
        (uint8_t)(irq_mask & 0xFF)         // Byte bajo de la máscara de interrupciones a limpiar
    };
    sx1262_write_command(SX126X_CMD_CLEAR_IRQ_STATUS, clear_irq, 2); // Pone en 0 las IRQs indicadas
}

// Configuración de radio LoRa en 915 MHz para transmisión
void sx1262_init_lora_tx(uint8_t payload_len) {
    sx1262_reset(); // Hace reset físico del transceptor

    uint8_t stdby = 0x00;
    sx1262_write_command(SX126X_CMD_SET_STANDBY, &stdby, 1); // Pone el chip en modo STANDBY para configurar

    uint8_t pkt_type = 0x01; // Protocolo LoRa
    sx1262_write_command(SX126X_CMD_SET_PACKET_TYPE, &pkt_type, 1); // Define el tipo de protocolo (LoRa)

    uint8_t cal_img[2] = { 0xE1, 0xE9 }; // Calibra filtros internos para la banda 902 - 928 MHz
    sx1262_write_command(SX126X_CMD_CALIBRATE_IMAGE, cal_img, 2);

    uint8_t rf_freq[4] = { 0x39, 0x30, 0x00, 0x00 }; // Frecuencia 915 MHz
    sx1262_write_command(SX126X_CMD_SET_RF_FREQUENCY, rf_freq, 4); // Configura la frecuencia portadora

    uint8_t dio2_rf = 0x01; // Configura DIO2 para controlar automáticamente el switch RF
    sx1262_write_command(SX126X_CMD_SET_DIO2_AS_RF_SWITCH, &dio2_rf, 1);

    uint8_t pa_config[4] = { 0x04, 0x07, 0x00, 0x01 };
    sx1262_write_command(SX126X_CMD_SET_PA_CONFIG, pa_config, 4); // Configura el amplificador interno para +22 dBm

    uint8_t tx_params[2] = { 0x16, 0x07 };
    sx1262_write_command(SX126X_CMD_SET_TX_PARAMS, tx_params, 2); // Define potencia de salida (+22 dBm) y rampa TX

    uint8_t buf_base[2] = { 0x00, 0x00 };
    sx1262_write_command(SX126X_CMD_SET_BUFFER_BASE_ADDR, buf_base, 2); // Fija inicio de RAM en 0x00 para TX y RX

    uint8_t mod_params[8] = { 0x07, 0x04, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00 }; // SF7, BW 125 kHz, CR 4/5
    sx1262_write_command(SX126X_CMD_SET_MODULATION_PARAMS, mod_params, 8); // Configura la modulación LoRa

    uint8_t pkt_params[9] = { 0x00, 0x0C, 0x00, payload_len, 0x01, 0x00, 0x00, 0x00, 0x00 };
    sx1262_write_command(SX126X_CMD_SET_PACKET_PARAMS, pkt_params, 9); // Define preámbulo (12), header explícito, tamaño y CRC

    uint8_t irq_params[8] = { 0x00, 0x01, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00 }; // TxDone -> DIO1
    sx1262_write_command(SX126X_CMD_SET_DIO_IRQ_PARAMS, irq_params, 8); // Enruta la interrupción TxDone al pin DIO1
}

// Carga datos en el buffer y dispara la transmisión no bloqueante
void sx1262_send_packet(const uint8_t *data, uint8_t length) {
    gpio_put(PIN_TXEN, 1); // Enciende etapa de transmisión (TX)
    gpio_put(PIN_RXEN, 0); // Apaga etapa de recepción (RX)

    sx1262_write_buffer(0x00, data, length); // Copia los datos a la dirección 0x00 de la RAM del chip

    uint8_t tx_timeout[3] = { 0x00, 0x00, 0x00 }; // Sin timeout (transmite hasta terminar el paquete)
    sx1262_write_command(SX126X_CMD_SET_TX, tx_timeout, 3); // Ordena al chip iniciar la transmisión por aire
}

// Apaga etapa de transmisión y limpia IRQ TxDone
void sx1262_finish_tx(void) {
    gpio_put(PIN_TXEN, 0); // Apaga etapa TX
    sx1262_clear_irq_status(SX126X_IRQ_TX_DONE); // Limpia la bandera de fin de transmisión
}

// Configuración de radio LoRa en 915 MHz para recepción
void sx1262_init_lora_rx(void) {
    sx1262_reset(); // Hace reset físico del transceptor

    uint8_t stdby = 0x00;
    sx1262_write_command(SX126X_CMD_SET_STANDBY, &stdby, 1); // Pone el chip en modo STANDBY

    uint8_t pkt_type = 0x01; // Protocolo LoRa
    sx1262_write_command(SX126X_CMD_SET_PACKET_TYPE, &pkt_type, 1); // Define protocolo LoRa

    uint8_t cal_img[2] = { 0xE1, 0xE9 }; // Calibra filtros internos para banda 902 - 928 MHz
    sx1262_write_command(SX126X_CMD_CALIBRATE_IMAGE, cal_img, 2);

    uint8_t rf_freq[4] = { 0x39, 0x30, 0x00, 0x00 }; // Frecuencia 915 MHz
    sx1262_write_command(SX126X_CMD_SET_RF_FREQUENCY, rf_freq, 4); // Configura frecuencia portadora

    uint8_t dio2_rf = 0x01; // Configura DIO2 para controlar automáticamente el switch RF
    sx1262_write_command(SX126X_CMD_SET_DIO2_AS_RF_SWITCH, &dio2_rf, 1);

    uint8_t buf_base[2] = { 0x00, 0x00 };
    sx1262_write_command(SX126X_CMD_SET_BUFFER_BASE_ADDR, buf_base, 2); // Fija inicio de RAM en 0x00 para TX y RX

    uint8_t mod_params[8] = { 0x07, 0x04, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00 }; // SF7, BW 125 kHz, CR 4/5
    sx1262_write_command(SX126X_CMD_SET_MODULATION_PARAMS, mod_params, 8); // Configura modulación LoRa

    uint8_t pkt_params[9] = { 0x00, 0x0C, 0x00, 0xFF, 0x01, 0x00, 0x00, 0x00, 0x00 };
    sx1262_write_command(SX126X_CMD_SET_PACKET_PARAMS, pkt_params, 9); // Preámbulo (12), header explícito, máx 255 bytes, CRC

    uint8_t irq_params[8] = { 0x00, 0x02, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00 }; // RxDone -> DIO1
    sx1262_write_command(SX126X_CMD_SET_DIO_IRQ_PARAMS, irq_params, 8); // Enruta la interrupción RxDone al pin DIO1
}

// Habilita la antena en RX y coloca el módem en escucha continua
void sx1262_start_rx_continuous(void) {
    gpio_put(PIN_RXEN, 1); // Enciende etapa de recepción (RX)
    gpio_put(PIN_TXEN, 0); // Apaga etapa de transmisión (TX)

    uint8_t rx_timeout[3] = { 0xFF, 0xFF, 0xFF }; // 0xFFFFFF = Modo recepción continua sin timeout
    sx1262_write_command(SX126X_CMD_SET_RX, rx_timeout, 3); // Pone el chip a escuchar paquetes indefinidamente
}