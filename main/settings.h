#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "canbus.h"
#include "esp_err.h"

typedef struct {
    canbus_cfg_t bus[CANBUS_NUM_BUSES];
    bool binary_serial;  /* BINSERIAL: start in GVRET binary mode without waiting for 0xE7 */
    bool console_can;    /* CONSOLECAN: dump frames as text when no protocol is active */
    uint8_t log_level;   /* LOGLEVEL: 0=debug 1=info 2=warn 3=error 4=off (UART0 log only) */
} settings_t;

extern settings_t g_settings;

/* Load from NVS (defaults for anything missing). Initializes NVS if needed. */
esp_err_t settings_load(void);
esp_err_t settings_save(void);
esp_err_t settings_factory_reset(void);
