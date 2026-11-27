/*
 * LAWICEL / slcan protocol handler (single bus).
 *
 * Commands are CR-terminated. A successful command answers CR; an error answers BEL.
 *   Sn        set bitrate (0=10k 1=20k 2=50k 3=100k 4=125k 5=250k 6=500k 7=800k 8=1M); channel must be closed
 *   O / L / C open normal / open listen-only / close
 *   tiiil<dd> transmit standard frame        Tiiiiiiiil<dd> extended frame
 *   riiil     transmit standard RTR          Riiiiiiiil     extended RTR
 *   F         status flags -> Fxx
 *   V / N     version -> V1013 / serial -> Nxxxx
 *   Zn        timestamps off/on (ms, 0..59999, appended as 4 hex digits)
 *   Xn        auto-poll off/on (only changes the z/Z transmit acknowledgement;
 *             received frames are always forwarded while open)
 *   P A s W M m U Q   accepted and ignored
 *
 * Original ESP32RET lawicel.cpp: Copyright (c) 2014-2020 Collin Kidder (MIT).
 */
#include "slcan.h"

#include <string.h>

static const uint32_t s_bitrates[] = {10000, 20000, 50000, 100000, 125000, 250000, 500000, 800000, 1000000};

static const char HEX[] = "0123456789ABCDEF";

static void reply_ok(slcan_t *s)
{
    s->host->write("\r", 1);
}

static void reply_err(slcan_t *s)
{
    s->host->write("\a", 1);
}

static int hexval(char c)
{
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'a' && c <= 'f') {
        return c - 'a' + 10;
    }
    if (c >= 'A' && c <= 'F') {
        return c - 'A' + 10;
    }
    return -1;
}

static bool parse_hex(const char *p, int digits, uint32_t *out)
{
    uint32_t v = 0;
    for (int i = 0; i < digits; i++) {
        int h = hexval(p[i]);
        if (h < 0) {
            return false;
        }
        v = (v << 4) | (uint32_t)h;
    }
    *out = v;
    return true;
}

void slcan_init(slcan_t *s, const proto_host_t *host, int bus)
{
    memset(s, 0, sizeof(*s));
    s->host = host;
    s->bus = bus;
    proto_bus_cfg_t cfg;
    host->get_bus_cfg(bus, &cfg);
    s->bitrate = cfg.bitrate;
}

void slcan_detach(slcan_t *s)
{
    s->open = false;
}

static void do_open(slcan_t *s, bool listen_only)
{
    if (s->open) {
        reply_err(s);
        return;
    }
    s->host->get_bus_cfg(s->bus, &s->saved_cfg);
    proto_bus_cfg_t cfg = {
        .enabled = true,
        .listen_only = listen_only,
        .bitrate = s->bitrate,
    };
    if (!s->host->set_bus_cfg(s->bus, &cfg)) {
        reply_err(s);
        return;
    }
    s->open = true;
    reply_ok(s);
}

static void do_close(slcan_t *s)
{
    if (s->open) {
        s->open = false;
        s->host->set_bus_cfg(s->bus, &s->saved_cfg);
    }
    /* Many clients send C unconditionally at start-up, so closing an already
     * closed channel is not treated as an error. */
    reply_ok(s);
}

static void do_transmit(slcan_t *s, const char *line, size_t len, bool ext, bool rtr)
{
    const int id_digits = ext ? 8 : 3;
    can_msg_t msg = {
        .bus = (uint8_t)s->bus,
        .extended = ext,
        .rtr = rtr,
    };
    uint32_t v;

    if (!s->open || len < (size_t)(1 + id_digits + 1) || !parse_hex(line + 1, id_digits, &v)) {
        reply_err(s);
        return;
    }
    if (v > (ext ? 0x1FFFFFFFUL : 0x7FFUL)) {
        reply_err(s);
        return;
    }
    msg.id = v;

    int dlc = hexval(line[1 + id_digits]);
    if (dlc < 0 || dlc > 8) {
        reply_err(s);
        return;
    }
    msg.len = (uint8_t)dlc;

    const char *data = line + 2 + id_digits;
    size_t data_chars = len - (size_t)(2 + id_digits);
    if (!rtr) {
        if (data_chars < (size_t)dlc * 2) {
            reply_err(s);
            return;
        }
        for (int i = 0; i < dlc; i++) {
            if (!parse_hex(data + i * 2, 2, &v)) {
                reply_err(s);
                return;
            }
            msg.data[i] = (uint8_t)v;
        }
    }

    proto_bus_cfg_t cfg;
    s->host->get_bus_cfg(s->bus, &cfg);
    if (cfg.listen_only || !s->host->send(&msg)) {
        reply_err(s);
        return;
    }
    if (s->autopoll) {
        s->host->write(ext ? "Z\r" : "z\r", 2);
    } else {
        reply_ok(s);
    }
}

static void do_status(slcan_t *s)
{
    proto_bus_status_t st;
    s->host->get_bus_status(s->bus, &st);
    uint8_t flags = 0;
    if (st.rx_overrun) {
        flags |= 0x01 | 0x08; /* RX FIFO full, data overrun */
    }
    if (st.tx_overrun) {
        flags |= 0x02;
    }
    if (st.state == PROTO_BUS_ERROR_WARNING) {
        flags |= 0x04;
    }
    if (st.state == PROTO_BUS_ERROR_PASSIVE || st.state == PROTO_BUS_OFF) {
        flags |= 0x20;
    }
    if (st.arb_lost) {
        flags |= 0x40;
    }
    if (st.bus_error || st.state == PROTO_BUS_OFF) {
        flags |= 0x80;
    }
    char r[4] = {'F', HEX[flags >> 4], HEX[flags & 0xF], '\r'};
    s->host->write(r, sizeof(r));
}

void slcan_handle_line(slcan_t *s, const char *line, size_t len)
{
    if (len == 0) {
        return;
    }

    switch (line[0]) {
    case 'S': {
        int idx = (len == 2) ? hexval(line[1]) : -1;
        if (s->open || idx < 0 || idx >= (int)(sizeof(s_bitrates) / sizeof(s_bitrates[0]))) {
            reply_err(s);
        } else {
            s->bitrate = s_bitrates[idx];
            reply_ok(s);
        }
        break;
    }
    case 'O':
        do_open(s, false);
        break;
    case 'L':
        do_open(s, true);
        break;
    case 'C':
        do_close(s);
        break;
    case 't':
        do_transmit(s, line, len, false, false);
        break;
    case 'T':
        do_transmit(s, line, len, true, false);
        break;
    case 'r':
        do_transmit(s, line, len, false, true);
        break;
    case 'R':
        do_transmit(s, line, len, true, true);
        break;
    case 'F':
        do_status(s);
        break;
    case 'V':
        s->host->write("V1013\r", 6);
        break;
    case 'N':
        s->host->write("NX2RT\r", 6);
        break;
    case 'Z':
        s->timestamps = (len > 1 && line[1] == '1');
        reply_ok(s);
        break;
    case 'X':
        s->autopoll = (len > 1 && line[1] == '1');
        reply_ok(s);
        break;
    case 'P':
    case 'A':
    case 's':
    case 'W':
    case 'M':
    case 'm':
    case 'U':
    case 'Q':
        reply_ok(s);
        break;
    default:
        reply_err(s);
        break;
    }
}

size_t slcan_encode(const slcan_t *s, const can_msg_t *msg, char *out, size_t cap)
{
    if (!s->open || msg->bus != s->bus || cap < SLCAN_MAX_FRAME_CHARS) {
        return 0;
    }
    size_t n = 0;
    if (msg->extended) {
        out[n++] = msg->rtr ? 'R' : 'T';
        for (int shift = 28; shift >= 0; shift -= 4) {
            out[n++] = HEX[(msg->id >> shift) & 0xF];
        }
    } else {
        out[n++] = msg->rtr ? 'r' : 't';
        for (int shift = 8; shift >= 0; shift -= 4) {
            out[n++] = HEX[(msg->id >> shift) & 0xF];
        }
    }
    uint8_t len = msg->len > 8 ? 8 : msg->len;
    out[n++] = HEX[len];
    if (!msg->rtr) {
        for (int i = 0; i < len; i++) {
            out[n++] = HEX[msg->data[i] >> 4];
            out[n++] = HEX[msg->data[i] & 0xF];
        }
    }
    if (s->timestamps) {
        uint32_t ms = (uint32_t)((msg->timestamp_us / 1000) % 60000);
        out[n++] = HEX[(ms >> 12) & 0xF];
        out[n++] = HEX[(ms >> 8) & 0xF];
        out[n++] = HEX[(ms >> 4) & 0xF];
        out[n++] = HEX[ms & 0xF];
    }
    out[n++] = '\r';
    return n;
}
