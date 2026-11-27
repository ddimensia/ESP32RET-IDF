#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "can_msg.h"

/* What the protocol handlers (GVRET, slcan) need from the rest of the
 * firmware. Implemented in main/ on the device; can be faked for host tests. */

typedef struct {
    bool enabled;
    bool listen_only;
    uint32_t bitrate;
} proto_bus_cfg_t;

typedef enum {
    PROTO_BUS_STOPPED,
    PROTO_BUS_ERROR_ACTIVE,
    PROTO_BUS_ERROR_WARNING,
    PROTO_BUS_ERROR_PASSIVE,
    PROTO_BUS_OFF,
} proto_bus_state_t;

typedef struct {
    proto_bus_state_t state;
    /* Sticky event flags: set since the previous get_bus_status() call. */
    bool rx_overrun;
    bool tx_overrun;
    bool arb_lost;
    bool bus_error;
} proto_bus_status_t;

typedef struct {
    /* Send bytes back to the connected host (response or frame data). */
    void (*write)(const void *data, size_t len);
    /* Queue a frame for transmission on msg->bus. Returns false if it was dropped. */
    bool (*send)(const can_msg_t *msg);
    int (*num_buses)(void);
    void (*get_bus_cfg)(int bus, proto_bus_cfg_t *cfg);
    /* Apply a bus configuration at runtime (not persisted). */
    bool (*set_bus_cfg)(int bus, const proto_bus_cfg_t *cfg);
    /* Read status and clear the sticky event flags. */
    void (*get_bus_status)(int bus, proto_bus_status_t *status);
    uint64_t (*time_us)(void);
} proto_host_t;
