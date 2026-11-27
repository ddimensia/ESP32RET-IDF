#pragma once

/* Byte transport to the host computer.
 * Currently the ESP32-S3's built-in USB-Serial-JTAG port. A future TinyUSB
 * (CDC + MSC) transport would implement the same three functions. */

#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"

esp_err_t link_init(void);

/* Thread-safe and non-blocking. Each call is written whole or dropped whole
 * (e.g. nobody is reading the port), so frames never get split. */
void link_write(const void *data, size_t len);

/* Blocks up to `wait`. Returns number of bytes read. */
int link_read(uint8_t *buf, size_t len, TickType_t wait);

uint32_t link_dropped_writes(void);
