/*
 * Host-side tests for components/can_proto (GVRET + slcan).
 * Build: see test/host/run.ps1 (MSVC) or:  cc -I../../components/can_proto/include test_protocols.c
 *        ../../components/can_proto/gvret.c ../../components/can_proto/slcan.c -o test && ./test
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "gvret.h"
#include "slcan.h"

/* ---------------------------------------------------------- fake host */

static uint8_t out[4096];
static size_t out_len;
static can_msg_t sent[16];
static int sent_count;
static proto_bus_cfg_t bus_cfg[2] = {{true, false, 500000}, {true, false, 250000}};
static int set_cfg_calls;
static proto_bus_status_t next_status;

static void f_write(const void *d, size_t n)
{
    memcpy(out + out_len, d, n);
    out_len += n;
}
static bool f_send(const can_msg_t *m)
{
    sent[sent_count++] = *m;
    return true;
}
static int f_num(void) { return 2; }
static void f_get(int b, proto_bus_cfg_t *c) { *c = bus_cfg[b]; }
static bool f_set(int b, const proto_bus_cfg_t *c)
{
    bus_cfg[b] = *c;
    set_cfg_calls++;
    return true;
}
static void f_status(int b, proto_bus_status_t *s)
{
    (void)b;
    *s = next_status;
}
static uint64_t f_time(void) { return 0x11223344; }

static const proto_host_t host = {f_write, f_send, f_num, f_get, f_set, f_status, f_time};

static void reset(void)
{
    out_len = 0;
    sent_count = 0;
    set_cfg_calls = 0;
    memset(&next_status, 0, sizeof(next_status));
}

/* ---------------------------------------------------------- test helpers */

static int failures;
#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);           \
            failures++;                                                      \
        }                                                                    \
    } while (0)

static void feed(gvret_t *g, const uint8_t *b, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        gvret_feed(g, b[i]);
    }
}

static bool out_is(const void *expect, size_t n)
{
    return out_len == n && memcmp(out, expect, n) == 0;
}

static void line(slcan_t *s, const char *l)
{
    slcan_handle_line(s, l, strlen(l));
}

static bool out_str(const char *s)
{
    return out_is(s, strlen(s));
}

/* ---------------------------------------------------------- GVRET */

static void test_gvret_handshake(void)
{
    /* SavvyCAN's exact connect sequence (gvretserial.cpp deviceConnected). */
    static const uint8_t hs[] = {0xE7, 0xE7, 0xF1, 0x0C, 0xF1, 0x06, 0xF1, 0x07, 0xF1, 0x01, 0xF1, 0x09};
    gvret_t g;
    reset();
    gvret_init(&g, &host);
    for (size_t i = 0; i < sizeof(hs); i++) {
        CHECK(gvret_feed(&g, hs[i])); /* every byte is GVRET */
    }
    CHECK(g.binary);
    static const uint8_t expect[] = {
        0xF1, 0x0C, 0x02,                                              /* 2 buses */
        0xF1, 0x06, 0x01, 0x20, 0xA1, 0x07, 0x00, 0x01, 0x90, 0xD0, 0x03, 0x00, /* 500k, 250k */
        0xF1, 0x07, GVRET_BUILD_NUM & 0xFF, GVRET_BUILD_NUM >> 8, 0x20, 0, 0, 0,
        0xF1, 0x01, 0x44, 0x33, 0x22, 0x11,                            /* time sync */
        0xF1, 0x09, 0xDE, 0xAD,                                        /* keepalive must not be swallowed */
    };
    CHECK(out_is(expect, sizeof(expect)));
}

static void test_gvret_send_frame(void)
{
    gvret_t g;
    reset();
    gvret_init(&g, &host);
    /* std 0x123 on bus 1, 3 bytes, trailing 0 (SavvyCAN piSendFrame layout) */
    static const uint8_t f1[] = {0xF1, 0x00, 0x23, 0x01, 0x00, 0x00, 0x01, 0x03, 0xAA, 0xBB, 0xCC, 0x00};
    feed(&g, f1, sizeof(f1));
    CHECK(sent_count == 1);
    CHECK(sent[0].id == 0x123 && !sent[0].extended && sent[0].bus == 1 && sent[0].len == 3);
    CHECK(sent[0].data[0] == 0xAA && sent[0].data[2] == 0xCC);

    /* ext 0x18DAF110 on bus 0, zero length */
    static const uint8_t f2[] = {0xF1, 0x00, 0x10, 0xF1, 0xDA, 0x98, 0x00, 0x00, 0x00};
    feed(&g, f2, sizeof(f2));
    CHECK(sent_count == 2);
    CHECK(sent[1].id == 0x18DAF110 && sent[1].extended && sent[1].len == 0 && sent[1].bus == 0);

    /* bus 2/3 don't exist: dropped, parser still resyncs */
    static const uint8_t f3[] = {0xF1, 0x00, 0x01, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0xF1, 0x09};
    feed(&g, f3, sizeof(f3));
    CHECK(sent_count == 2);
    CHECK(out_is((const uint8_t[]){0xF1, 0x09, 0xDE, 0xAD}, 4));
}

static void test_gvret_setup_bus(void)
{
    gvret_t g;
    reset();
    gvret_init(&g, &host);
    /* bus0: flags|enabled|listen-only, 250000; bus1: flags only (disabled), 125000; trailing 0 */
    uint32_t w0 = 0x80000000u | 0x40000000u | 0x20000000u | 250000;
    uint32_t w1 = 0x80000000u | 125000;
    uint8_t cmd[] = {0xF1, 0x05,
                     (uint8_t)w0, (uint8_t)(w0 >> 8), (uint8_t)(w0 >> 16), (uint8_t)(w0 >> 24),
                     (uint8_t)w1, (uint8_t)(w1 >> 8), (uint8_t)(w1 >> 16), (uint8_t)(w1 >> 24),
                     0x00};
    for (size_t i = 0; i < sizeof(cmd) - 1; i++) {
        CHECK(gvret_feed(&g, cmd[i]));
    }
    CHECK(!gvret_feed(&g, 0x00)); /* trailing byte falls through to text, which ignores it */
    CHECK(set_cfg_calls == 2);
    CHECK(bus_cfg[0].enabled && bus_cfg[0].listen_only && bus_cfg[0].bitrate == 250000);
    CHECK(!bus_cfg[1].enabled && bus_cfg[1].bitrate == 125000);
    bus_cfg[0] = (proto_bus_cfg_t){true, false, 500000};
    bus_cfg[1] = (proto_bus_cfg_t){true, false, 250000};
}

static void test_gvret_encode(void)
{
    can_msg_t m = {.timestamp_us = 0x0102030405ULL, .id = 0x18DAF110, .bus = 1, .len = 2, .extended = true,
                   .data = {0x55, 0x66}};
    uint8_t b[64];
    size_t n = gvret_encode_binary(&m, b, sizeof(b));
    static const uint8_t expect[] = {0xF1, 0x00, 0x05, 0x04, 0x03, 0x02, 0x10, 0xF1, 0xDA, 0x98, 0x12, 0x55, 0x66, 0x00};
    CHECK(n == sizeof(expect) && memcmp(b, expect, n) == 0);
    CHECK(gvret_encode_binary(&m, b, 5) == 0); /* too small */

    char t[64];
    m.extended = false;
    m.id = 0x7DF;
    n = gvret_encode_text(&m, t, sizeof(t));
    CHECK(n > 0 && strcmp(t, "33752069 - 7df S 1 2 55 66\r\n") == 0);
}

static void test_gvret_text_passthrough(void)
{
    gvret_t g;
    gvret_init(&g, &host);
    CHECK(!gvret_feed(&g, 'O'));
    CHECK(!gvret_feed(&g, '\r'));
    CHECK(!g.binary);
}

/* ---------------------------------------------------------- slcan */

static void test_slcan_open_send_close(void)
{
    slcan_t s;
    reset();
    slcan_init(&s, &host, 0);
    line(&s, "C");
    CHECK(out_str("\r"));
    reset();
    line(&s, "S4");
    CHECK(out_str("\r") && s.bitrate == 125000);
    reset();
    line(&s, "O");
    CHECK(out_str("\r") && s.open);
    CHECK(bus_cfg[0].enabled && !bus_cfg[0].listen_only && bus_cfg[0].bitrate == 125000);
    reset();
    line(&s, "S6"); /* not allowed while open */
    CHECK(out_str("\a"));

    reset();
    line(&s, "t1232AABB");
    CHECK(out_str("\r") && sent_count == 1);
    CHECK(sent[0].id == 0x123 && sent[0].len == 2 && sent[0].data[1] == 0xBB && !sent[0].extended && sent[0].bus == 0);

    reset();
    line(&s, "T18DAF1108" "0102030405060708");
    CHECK(out_str("\r") && sent_count == 1 && sent[0].extended && sent[0].id == 0x18DAF110 && sent[0].data[7] == 8);

    reset();
    line(&s, "r7DF8");
    CHECK(out_str("\r") && sent[0].rtr && sent[0].len == 8);

    reset();
    line(&s, "t8001");     /* id > 0x7FF */
    line(&s, "t1232AA");   /* too few data chars */
    line(&s, "t12390");    /* dlc 9 */
    line(&s, "tXYZ0");     /* bad hex */
    CHECK(out_str("\a\a\a\a") && sent_count == 0);

    reset();
    line(&s, "X1");
    line(&s, "t1230");
    line(&s, "T000000010");
    CHECK(out_str("\rz\rZ\r"));

    reset();
    line(&s, "C");
    CHECK(out_str("\r") && !s.open);
    CHECK(bus_cfg[0].bitrate == 500000); /* original config restored */

    reset();
    line(&s, "t1230"); /* closed */
    CHECK(out_str("\a"));
}

static void test_slcan_listen_only(void)
{
    slcan_t s;
    reset();
    slcan_init(&s, &host, 0);
    line(&s, "L");
    CHECK(s.open && bus_cfg[0].listen_only);
    reset();
    line(&s, "t1230");
    CHECK(out_str("\a") && sent_count == 0);
    line(&s, "C");
}

static void test_slcan_encode(void)
{
    slcan_t s;
    reset();
    slcan_init(&s, &host, 0);
    char b[64];
    can_msg_t m = {.timestamp_us = 61234567, .id = 0x7E8, .bus = 0, .len = 3, .data = {0x03, 0x41, 0x0C}};
    CHECK(slcan_encode(&s, &m, b, sizeof(b)) == 0); /* closed */
    line(&s, "O");
    size_t n = slcan_encode(&s, &m, b, sizeof(b));
    b[n] = 0;
    CHECK(strcmp(b, "t7E8303410C\r") == 0);

    line(&s, "Z1");
    n = slcan_encode(&s, &m, b, sizeof(b));
    b[n] = 0;
    CHECK(strcmp(b, "t7E8303410C04D2\r") == 0); /* 61234 ms % 60000 = 1234 = 0x04D2 */

    m.bus = 1;
    CHECK(slcan_encode(&s, &m, b, sizeof(b)) == 0); /* other bus not exposed */

    m.bus = 0;
    m.extended = true;
    m.rtr = true;
    m.id = 0x1ABCDEF0;
    m.len = 4;
    line(&s, "Z0");
    n = slcan_encode(&s, &m, b, sizeof(b));
    b[n] = 0;
    CHECK(strcmp(b, "R1ABCDEF04\r") == 0);
    line(&s, "C");
}

static void test_slcan_status_and_info(void)
{
    slcan_t s;
    reset();
    slcan_init(&s, &host, 0);
    line(&s, "V");
    CHECK(out_str("V1013\r"));
    reset();
    next_status.state = PROTO_BUS_ERROR_PASSIVE;
    next_status.rx_overrun = true;
    line(&s, "F");
    CHECK(out_str("F29\r"));
    reset();
    line(&s, "?");
    CHECK(out_str("\a"));
}

int main(void)
{
    test_gvret_handshake();
    test_gvret_send_frame();
    test_gvret_setup_bus();
    test_gvret_encode();
    test_gvret_text_passthrough();
    test_slcan_open_send_close();
    test_slcan_listen_only();
    test_slcan_encode();
    test_slcan_status_and_info();
    if (failures) {
        printf("%d check(s) failed\n", failures);
        return 1;
    }
    printf("all protocol tests passed\n");
    return 0;
}
