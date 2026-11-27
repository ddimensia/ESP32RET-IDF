#pragma once

#include <stdbool.h>
#include <stdint.h>

/* A classic CAN frame, tagged with the bus it came from (or is going to).
 * Deliberately free of ESP-IDF types so the protocol code can be built and
 * tested on a host machine. */
typedef struct {
    uint64_t timestamp_us; /* esp_timer time at reception; 0 for locally built frames */
    uint32_t id;
    uint8_t bus;
    uint8_t len;           /* 0..8. For RTR frames this is the requested DLC */
    bool extended;
    bool rtr;
    uint8_t data[8];
} can_msg_t;
