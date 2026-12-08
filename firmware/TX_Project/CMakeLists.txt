# Generated Cmake Pico project file

cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Initialise pico_sdk from installed location
# (note this can come from environment, CMake cache etc)

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.3.1)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico CACHE STRING "Board type")

# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)

project(TX_Project C CXX ASM)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

# Archivos compartidos con el RX (driver LoRa, formato de la trama y CRC)
set(COMUN ${CMAKE_CURRENT_LIST_DIR}/../comun)

add_executable(TX_Project
        TX_Project.c
        sensores.c
        ${COMUN}/sx1262_driver.c
        ${COMUN}/crc16.c)

pico_set_program_name(TX_Project "TX_Project")
pico_set_program_version(TX_Project "3.0")

# Salida por USB (monitor serial)
pico_enable_stdio_uart(TX_Project 0)
pico_enable_stdio_usb(TX_Project 1)

target_link_libraries(TX_Project
        pico_stdlib
        hardware_spi
        hardware_i2c
        hardware_adc
        hardware_gpio
        hardware_pwm
        hardware_irq
        hardware_sync)

target_include_directories(TX_Project PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}
        ${COMUN})

pico_add_extra_outputs(TX_Project)
