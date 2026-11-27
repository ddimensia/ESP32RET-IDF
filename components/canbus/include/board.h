#pragma once

/* Autosport Labs ESP32-CAN-X2 (ESP32-S3-WROOM-1-N8R8).
 * Source: https://wiki.autosportlabs.com/ESP32-CAN-X2 */

#include "driver/gpio.h"
#include "driver/spi_master.h"

/* CAN1 on the board silkscreen: ESP32-S3 on-chip TWAI controller. */
#define BOARD_TWAI_TX_GPIO      GPIO_NUM_7
#define BOARD_TWAI_RX_GPIO      GPIO_NUM_6

/* CAN2 on the board silkscreen: MCP2515 on SPI. */
#define BOARD_MCP2515_SPI_HOST  SPI2_HOST
#define BOARD_MCP2515_SCLK_GPIO GPIO_NUM_12
#define BOARD_MCP2515_MOSI_GPIO GPIO_NUM_11
#define BOARD_MCP2515_MISO_GPIO GPIO_NUM_13
#define BOARD_MCP2515_CS_GPIO   GPIO_NUM_10
#define BOARD_MCP2515_INT_GPIO  GPIO_NUM_3
#define BOARD_MCP2515_OSC_HZ    16000000
#define BOARD_MCP2515_SPI_HZ    10000000

#define BOARD_LED_GPIO          GPIO_NUM_2
#define BOARD_BOOT_BUTTON_GPIO  GPIO_NUM_0
