#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "can_msg.h"
#include "proto_host.h"

/* LAWICEL / slcan ASCII protocol for a single bus.
 * Compatible with Linux slcand, python-can "slcan" and SavvyCAN's LAWICEL mode. */

#define SLCAN_MAX_FRAME_CHARS 32 /* "T1FFFFFFF8" + 16 data + 4 timestamp + CR */

typedef struct {
    const proto_host_t *host;
    int bus;
    bool open;
    bool timestamps;
    bool autopoll;
    uint32_t bitrate;             /* set by Sn, applied by O/L */
    proto_bus_cfg_t saved_cfg;    /* bus config before O/L, restored by C */
} slcan_t;

void slcan_init(slcan_t *s, const proto_host_t *host, int bus);

/* Handle one complete command line, without its CR terminator. */
void slcan_handle_line(slcan_t *s, const char *line, size_t len);

/* Forget an open channel without touching the bus (host switched to GVRET). */
void slcan_detach(slcan_t *s);

/* Encode a received frame. Returns chars written (0 if it is not for this channel). */
size_t slcan_encode(const slcan_t *s, const can_msg_t *msg, char *out, size_t cap);
