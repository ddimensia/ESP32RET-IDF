/*
 * GVRET protocol handler.
 *
 * Ported from ESP32RET gvret_comm.cpp / commbuffer.cpp:
 * Copyright (c) 2014-2020 Collin Kidder, Michael Neuweiler (MIT License)
 *
 * Wire format summary (host -> device), every command starts with 0xF1:
 *   F1 00 id[4] bus len data[len] chk   send frame (id bit31 = extended)
 *   F1 01                               time sync -> F1 01 micros[4]
 *   F1 02 / F1 03                       digital / analog inputs (always zero)
 *   F1 04 x                             set digital outputs (ignored)
 *   F1 05 can0[4] can1[4]               bus setup (bit31 = flags valid,
 *                                       bit30 = enabled, bit29 = listen only,
 *                                       low 20 bits = bitrate)
 *   F1 06                               bus params -> F1 06 (en|lo<<4) rate[4] x2
 *   F1 07                               device info -> F1 07 build[2] 20 00 00 00
 *   F1 08 x / F1 0A x                   single-wire mode / system type (ignored)
 *   F1 09                               keepalive -> F1 09 DE AD
 *   F1 0B <frame as for 00>             echo frame back as if received
 *   F1 0C                               number of buses -> F1 0C n
 *   F1 0D                               extended buses -> F1 0D + 15 zero bytes
 *   F1 0E x[12]                         set extended buses (ignored)
 *   E7                                  switch frame output to binary
 */
#include "gvret.h"

#include <stdio.h>
#include <string.h>

enum {
    PROTO_BUILD_CAN_FRAME = 0,
    PROTO_TIME_SYNC = 1,
    PROTO_DIG_INPUTS = 2,
    PROTO_ANA_INPUTS = 3,
    PROTO_SET_DIG_OUT = 4,
    PROTO_SETUP_CANBUS = 5,
    PROTO_GET_CANBUS_PARAMS = 6,
    PROTO_GET_DEV_INFO = 7,
    PROTO_SET_SW_MODE = 8,
    PROTO_KEEPALIVE = 9,
    PROTO_SET_SYSTYPE = 10,
    PROTO_ECHO_CAN_FRAME = 11,
    PROTO_GET_NUMBUSES = 12,
    PROTO_GET_EXT_BUSES = 13,
    PROTO_SET_EXT_BUSES = 14,
};

enum {
    ST_IDLE,
    ST_GET_COMMAND,
    ST_BUILD_CAN_FRAME,
    ST_ECHO_CAN_FRAME,
    ST_SETUP_CANBUS,
    ST_SKIP_ONE,      /* commands with a single ignored argument byte */
    ST_SETUP_EXT_BUSES,
};

static void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

static uint8_t xor_checksum(const uint8_t *buf, size_t len)
{
    uint8_t v = 0;
    for (size_t i = 0; i < len; i++) {
        v ^= buf[i];
    }
    return v;
}

void gvret_init(gvret_t *g, const proto_host_t *host)
{
    memset(g, 0, sizeof(*g));
    g->host = host;
    g->state = ST_IDLE;
}

size_t gvret_encode_binary(const can_msg_t *msg, uint8_t *out, size_t cap)
{
    size_t need = 12 + msg->len;
    if (cap < need) {
        return 0;
    }
    uint32_t id = msg->id;
    if (msg->extended) {
        id |= 1UL << 31;
    }
    out[0] = 0xF1;
    out[1] = PROTO_BUILD_CAN_FRAME;
    put_u32(&out[2], (uint32_t)msg->timestamp_us);
    put_u32(&out[6], id);
    out[10] = (uint8_t)(msg->len | (msg->bus << 4));
    memcpy(&out[11], msg->data, msg->len);
    out[11 + msg->len] = 0; /* checksum slot; GVRET has always sent 0 here */
    return need;
}

size_t gvret_encode_text(const can_msg_t *msg, char *out, size_t cap)
{
    int n = snprintf(out, cap, "%lu - %lx %c %u %u", (unsigned long)(uint32_t)msg->timestamp_us,
                     (unsigned long)msg->id, msg->extended ? 'X' : 'S', msg->bus, msg->len);
    for (int i = 0; i < msg->len && n > 0 && (size_t)n < cap; i++) {
        n += snprintf(out + n, cap - n, " %x", msg->data[i]);
    }
    if (n > 0 && (size_t)n < cap) {
        n += snprintf(out + n, cap - n, "\r\n");
    }
    return (n > 0 && (size_t)n < cap) ? (size_t)n : 0;
}

/* Bus setup word from F1 05: see header comment for bit layout. */
static void apply_bus_word(gvret_t *g, int bus, uint32_t word)
{
    if (bus >= g->host->num_buses()) {
        return;
    }
    proto_bus_cfg_t cfg;
    g->host->get_bus_cfg(bus, &cfg);

    if (word > 0) {
        if (word & 0x80000000UL) {
            cfg.enabled = (word & 0x40000000UL) != 0;
            cfg.listen_only = (word & 0x20000000UL) != 0;
        } else {
            cfg.enabled = true; /* legacy clients: non-zero speed means enable */
        }
        uint32_t speed = word & 0xFFFFF;
        if (speed > 1000000) {
            speed = 1000000;
        }
        if (speed > 0) {
            cfg.bitrate = speed;
        }
    } else {
        cfg.enabled = false;
    }
    g->host->set_bus_cfg(bus, &cfg);
}

static void reply_bus_params(gvret_t *g)
{
    uint8_t r[12] = {0xF1, PROTO_GET_CANBUS_PARAMS};
    for (int bus = 0; bus < 2; bus++) {
        proto_bus_cfg_t cfg = {0};
        if (bus < g->host->num_buses()) {
            g->host->get_bus_cfg(bus, &cfg);
        }
        r[2 + bus * 5] = (uint8_t)((cfg.enabled ? 1 : 0) | ((cfg.listen_only ? 1 : 0) << 4));
        put_u32(&r[3 + bus * 5], cfg.bitrate);
    }
    g->host->write(r, sizeof(r));
}

static void handle_command(gvret_t *g, uint8_t cmd)
{
    g->step = 0;
    g->state = ST_IDLE;

    switch (cmd) {
    case PROTO_BUILD_CAN_FRAME:
        g->state = ST_BUILD_CAN_FRAME;
        break;
    case PROTO_TIME_SYNC: {
        /* SavvyCAN sends no argument after 01 (its handshake is ...F1 01 F1 09),
         * so unlike the original firmware we go straight back to idle. */
        uint8_t r[6] = {0xF1, PROTO_TIME_SYNC};
        put_u32(&r[2], (uint32_t)g->host->time_us());
        g->host->write(r, sizeof(r));
        break;
    }
    case PROTO_DIG_INPUTS: {
        uint8_t r[4] = {0xF1, PROTO_DIG_INPUTS, 0};
        r[3] = xor_checksum(r, 3);
        g->host->write(r, sizeof(r));
        break;
    }
    case PROTO_ANA_INPUTS: {
        uint8_t r[17] = {0xF1, PROTO_ANA_INPUTS}; /* 7 x uint16 zero, then checksum */
        r[16] = xor_checksum(r, 16);
        g->host->write(r, sizeof(r));
        break;
    }
    case PROTO_SET_DIG_OUT:
    case PROTO_SET_SW_MODE:
    case PROTO_SET_SYSTYPE:
        g->state = ST_SKIP_ONE;
        break;
    case PROTO_SETUP_CANBUS:
        g->state = ST_SETUP_CANBUS;
        break;
    case PROTO_GET_CANBUS_PARAMS:
        reply_bus_params(g);
        break;
    case PROTO_GET_DEV_INFO: {
        uint8_t r[8] = {0xF1, PROTO_GET_DEV_INFO, GVRET_BUILD_NUM & 0xFF, GVRET_BUILD_NUM >> 8, 0x20, 0, 0, 0};
        g->host->write(r, sizeof(r));
        break;
    }
    case PROTO_KEEPALIVE: {
        static const uint8_t r[4] = {0xF1, PROTO_KEEPALIVE, 0xDE, 0xAD};
        g->host->write(r, sizeof(r));
        break;
    }
    case PROTO_ECHO_CAN_FRAME:
        g->state = ST_ECHO_CAN_FRAME;
        break;
    case PROTO_GET_NUMBUSES: {
        uint8_t r[3] = {0xF1, PROTO_GET_NUMBUSES, (uint8_t)g->host->num_buses()};
        g->host->write(r, sizeof(r));
        break;
    }
    case PROTO_GET_EXT_BUSES: {
        uint8_t r[17] = {0xF1, PROTO_GET_EXT_BUSES}; /* no SWCAN/LIN on this board */
        g->host->write(r, sizeof(r));
        break;
    }
    case PROTO_SET_EXT_BUSES:
        g->state = ST_SETUP_EXT_BUSES;
        break;
    default:
        /* Unknown (incl. CAN-FD commands 20-22): ignore and resync on next F1. */
        break;
    }
}

/* Shared by "send frame" and "echo frame": id[4] bus len data[len] checksum. */
static bool build_frame_byte(gvret_t *g, uint8_t b, uint8_t bus_mask)
{
    switch (g->step) {
    case 0:
        memset(&g->out, 0, sizeof(g->out));
        g->build_int = b;
        break;
    case 1:
        g->build_int |= (uint32_t)b << 8;
        break;
    case 2:
        g->build_int |= (uint32_t)b << 16;
        break;
    case 3:
        g->build_int |= (uint32_t)b << 24;
        g->out.extended = (g->build_int & (1UL << 31)) != 0;
        g->out.id = g->build_int & 0x7FFFFFFF;
        break;
    case 4:
        g->out_bus = b & bus_mask;
        break;
    case 5:
        g->out.len = b & 0x0F;
        if (g->out.len > 8) {
            g->out.len = 8;
        }
        break;
    default:
        if (g->step < g->out.len + 6) {
            g->out.data[g->step - 6] = b;
        } else {
            return true; /* checksum byte: frame complete (checksum not validated, as upstream) */
        }
        break;
    }
    g->step++;
    return false;
}

bool gvret_feed(gvret_t *g, uint8_t b)
{
    switch (g->state) {
    case ST_IDLE:
        if (b == 0xF1) {
            g->state = ST_GET_COMMAND;
            return true;
        }
        if (b == 0xE7) {
            g->binary = true;
            return true;
        }
        return false;

    case ST_GET_COMMAND:
        handle_command(g, b);
        return true;

    case ST_BUILD_CAN_FRAME:
        if (build_frame_byte(g, b, 0x03)) {
            g->state = ST_IDLE;
            g->out.bus = g->out_bus;
            if (g->out_bus < g->host->num_buses()) {
                g->host->send(&g->out);
            }
        }
        return true;

    case ST_ECHO_CAN_FRAME:
        if (build_frame_byte(g, b, 0x01)) {
            g->state = ST_IDLE;
            g->out.bus = g->out_bus;
            g->out.timestamp_us = g->host->time_us();
            uint8_t buf[GVRET_MAX_FRAME_BYTES];
            size_t n = gvret_encode_binary(&g->out, buf, sizeof(buf));
            g->host->write(buf, n);
        }
        return true;

    case ST_SETUP_CANBUS:
        if ((g->step & 3) == 0) {
            g->build_int = b;
        } else {
            g->build_int |= (uint32_t)b << (8 * (g->step & 3));
        }
        if (g->step == 3) {
            apply_bus_word(g, 0, g->build_int);
        } else if (g->step == 7) {
            apply_bus_word(g, 1, g->build_int);
            g->state = ST_IDLE;
        }
        g->step++;
        return true;

    case ST_SKIP_ONE:
        g->state = ST_IDLE;
        return true;

    case ST_SETUP_EXT_BUSES:
        if (++g->step >= 12) {
            g->state = ST_IDLE;
        }
        return true;
    }

    g->state = ST_IDLE;
    return false;
}
