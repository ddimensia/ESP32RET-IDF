#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"

#include "can_msg.h"

/* Bus 0 = on-chip TWAI ("CAN1" on the board), bus 1 = MCP2515 ("CAN2"). */
#define CANBUS_NUM_BUSES 2

typedef struct {
    bool enabled;
    bool listen_only;
    uint32_t bitrate;
} canbus_cfg_t;

typedef enum {
    CANBUS_STATE_STOPPED,
    CANBUS_STATE_ERROR_ACTIVE,
    CANBUS_STATE_ERROR_WARNING,
    CANBUS_STATE_ERROR_PASSIVE,
    CANBUS_STATE_BUS_OFF,
} canbus_state_t;

typedef struct {
    canbus_state_t state;
    uint16_t tec;
    uint16_t rec;
    uint32_t rx_frames;
    uint32_t rx_dropped;   /* RX queue full: frames lost before the host saw them */
    uint32_t tx_frames;    /* completed successfully */
    uint32_t tx_failed;    /* completed with error */
    uint32_t tx_dropped;   /* never queued: no TX slot / driver queue full / bus not running */
    uint32_t bus_errors;
    uint32_t arb_lost;
    uint32_t recoveries;   /* automatic bus-off recoveries started */
} canbus_status_t;

/* Sticky event bits returned (and cleared) by canbus_take_events(). */
#define CANBUS_EVT_RX_OVERRUN (1u << 0)
#define CANBUS_EVT_TX_OVERRUN (1u << 1)
#define CANBUS_EVT_ARB_LOST   (1u << 2)
#define CANBUS_EVT_BUS_ERROR  (1u << 3)

/* Bring up SPI, GPIO ISR service and the control task, then apply the initial
 * configuration of every bus. Blocks until done. */
esp_err_t canbus_start(const canbus_cfg_t initial[CANBUS_NUM_BUSES]);

const char *canbus_name(int bus);

/* Reconfigure a bus (restarts the controller if anything changed). Blocking. */
esp_err_t canbus_configure(int bus, const canbus_cfg_t *cfg);
void canbus_get_config(int bus, canbus_cfg_t *cfg);

/* Queue a frame for transmission on msg->bus. Non-blocking; false if dropped. */
bool canbus_send(const can_msg_t *msg);

/* Next received frame from any bus. */
bool canbus_receive(can_msg_t *msg, TickType_t wait);

void canbus_get_status(int bus, canbus_status_t *status);
uint32_t canbus_take_events(int bus);
