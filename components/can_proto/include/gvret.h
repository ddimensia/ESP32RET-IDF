#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "can_msg.h"
#include "proto_host.h"

/* GVRET binary protocol, as spoken by SavvyCAN.
 * Ported from collin80/ESP32RET gvret_comm.cpp (MIT). */

#define GVRET_BUILD_NUM 700

/* Worst-case encoded size of one frame (binary or text). */
#define GVRET_MAX_FRAME_BYTES 64

typedef struct {
    const proto_host_t *host;
    bool binary;        /* host sent 0xE7: stream frames in binary */
    uint8_t state;
    uint8_t step;
    uint8_t out_bus;
    uint32_t build_int;
    can_msg_t out;
} gvret_t;

void gvret_init(gvret_t *g, const proto_host_t *host);

/* Feed one byte from the host. Returns true if the GVRET parser consumed it;
 * false means the byte is not GVRET and should be treated as text. */
bool gvret_feed(gvret_t *g, uint8_t byte);

/* Encode a received frame into the binary stream format. Returns bytes written. */
size_t gvret_encode_binary(const can_msg_t *msg, uint8_t *out, size_t cap);

/* Encode a received frame in the human-readable console format. */
size_t gvret_encode_text(const can_msg_t *msg, char *out, size_t cap);
