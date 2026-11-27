#include "port.h"

#include <ctype.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "canbus.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "gvret.h"
#include "link.h"
#include "settings.h"
#include "slcan.h"

static const char *TAG = "port";

#define PORT_CORE          0
#define RX_TASK_PRIO       9
#define ROUTER_TASK_PRIO   10
#define PORT_LINE_MAX           128
#define ROUTER_BUF         2048
#define SLCAN_BUS          0   /* slcan exposes only the on-chip TWAI bus */

static gvret_t s_gvret;
static slcan_t s_slcan;
static char s_line[PORT_LINE_MAX + 1];
static size_t s_line_len;
static bool s_line_overflow;

/* ------------------------------------------------------ proto_host glue */

static void host_write(const void *data, size_t len)
{
    link_write(data, len);
}

static bool host_send(const can_msg_t *msg)
{
    return canbus_send(msg);
}

static int host_num_buses(void)
{
    return CANBUS_NUM_BUSES;
}

static void host_get_bus_cfg(int bus, proto_bus_cfg_t *cfg)
{
    canbus_cfg_t c;
    canbus_get_config(bus, &c);
    cfg->enabled = c.enabled;
    cfg->listen_only = c.listen_only;
    cfg->bitrate = c.bitrate;
}

static bool host_set_bus_cfg(int bus, const proto_bus_cfg_t *cfg)
{
    canbus_cfg_t c = {.enabled = cfg->enabled, .listen_only = cfg->listen_only, .bitrate = cfg->bitrate};
    esp_err_t err = canbus_configure(bus, &c);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "configure %s failed: %s", canbus_name(bus), esp_err_to_name(err));
    }
    return err == ESP_OK;
}

static void host_get_bus_status(int bus, proto_bus_status_t *out)
{
    canbus_status_t st;
    canbus_get_status(bus, &st);
    uint32_t ev = canbus_take_events(bus);
    static const proto_bus_state_t map[] = {
        [CANBUS_STATE_STOPPED] = PROTO_BUS_STOPPED,
        [CANBUS_STATE_ERROR_ACTIVE] = PROTO_BUS_ERROR_ACTIVE,
        [CANBUS_STATE_ERROR_WARNING] = PROTO_BUS_ERROR_WARNING,
        [CANBUS_STATE_ERROR_PASSIVE] = PROTO_BUS_ERROR_PASSIVE,
        [CANBUS_STATE_BUS_OFF] = PROTO_BUS_OFF,
    };
    out->state = map[st.state];
    out->rx_overrun = ev & CANBUS_EVT_RX_OVERRUN;
    out->tx_overrun = ev & CANBUS_EVT_TX_OVERRUN;
    out->arb_lost = ev & CANBUS_EVT_ARB_LOST;
    out->bus_error = ev & CANBUS_EVT_BUS_ERROR;
}

static uint64_t host_time_us(void)
{
    return (uint64_t)esp_timer_get_time();
}

static const proto_host_t s_host = {
    .write = host_write,
    .send = host_send,
    .num_buses = host_num_buses,
    .get_bus_cfg = host_get_bus_cfg,
    .set_bus_cfg = host_set_bus_cfg,
    .get_bus_status = host_get_bus_status,
    .time_us = host_time_us,
};

/* ------------------------------------------------------------- console */

static void con_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void con_printf(const char *fmt, ...)
{
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n > 0) {
        link_write(buf, n < (int)sizeof(buf) ? (size_t)n : sizeof(buf) - 1);
    }
}

static const char *state_name(canbus_state_t s)
{
    static const char *names[] = {"stopped", "error-active", "error-warning", "error-passive", "bus-off"};
    return s <= CANBUS_STATE_BUS_OFF ? names[s] : "?";
}

static void print_help(void)
{
    con_printf("\r\nESP32RET for ESP32-CAN-X2 (GVRET build %d)\r\n\r\n", GVRET_BUILD_NUM);
    con_printf("Commands (end with CR or LF):\r\n");
    con_printf("  h / ?            this help\r\n");
    con_printf("  STATUS           bus state and counters\r\n");
    con_printf("  FACTORYRESET     erase saved settings (takes effect after REBOOT)\r\n");
    con_printf("  REBOOT           restart\r\n\r\n");
    con_printf("Config (KEY=value, saved immediately):\r\n");
    for (int i = 0; i < CANBUS_NUM_BUSES; i++) {
        const canbus_cfg_t *c = &g_settings.bus[i];
        con_printf("  CANEN%d=%d  CANSPEED%d=%lu  CANLISTENONLY%d=%d   (%s)\r\n", i, c->enabled, i,
                   (unsigned long)c->bitrate, i, c->listen_only, i == 0 ? "on-chip TWAI, slcan bus" : "MCP2515");
        con_printf("  CANSEND%d=ID,LEN,B0,B1,...   e.g. CANSEND%d=0x200,2,0x11,0x22\r\n", i, i);
    }
    con_printf("  BINSERIAL=%d   start in GVRET binary mode\r\n", g_settings.binary_serial);
    con_printf("  CONSOLECAN=%d  print frames as text when no protocol is active\r\n", g_settings.console_can);
    con_printf("  LOGLEVEL=%d    UART0 log level (0=debug 1=info 2=warn 3=error 4=off)\r\n\r\n", g_settings.log_level);
    con_printf("slcan (LAWICEL) commands drive CAN0: Sn O L C t T r R F V N Z X\r\n");
}

static void print_status(void)
{
    for (int i = 0; i < CANBUS_NUM_BUSES; i++) {
        canbus_cfg_t c;
        canbus_status_t st;
        canbus_get_config(i, &c);
        canbus_get_status(i, &st);
        con_printf("%s: %s, %lu bps%s, TEC %u REC %u\r\n", canbus_name(i), state_name(st.state),
                   (unsigned long)c.bitrate, c.listen_only ? " listen-only" : "", st.tec, st.rec);
        con_printf("  rx %lu (dropped %lu)  tx %lu (failed %lu, dropped %lu)\r\n", (unsigned long)st.rx_frames,
                   (unsigned long)st.rx_dropped, (unsigned long)st.tx_frames, (unsigned long)st.tx_failed,
                   (unsigned long)st.tx_dropped);
        con_printf("  bus errors %lu  arb lost %lu  bus-off recoveries %lu\r\n", (unsigned long)st.bus_errors,
                   (unsigned long)st.arb_lost, (unsigned long)st.recoveries);
    }
    con_printf("host link: %lu writes dropped\r\n", (unsigned long)link_dropped_writes());
    con_printf("mode: %s\r\n", s_slcan.open ? "slcan" : s_gvret.binary ? "gvret binary" : "console");
}

static void apply_log_level(void)
{
    static const esp_log_level_t map[] = {ESP_LOG_DEBUG, ESP_LOG_INFO, ESP_LOG_WARN, ESP_LOG_ERROR, ESP_LOG_NONE};
    esp_log_level_set("*", map[g_settings.log_level <= 4 ? g_settings.log_level : 1]);
}

/* "CANEN1" with prefix "CANEN" -> 1; -1 if no valid bus suffix. */
static int bus_suffix(const char *key, const char *prefix)
{
    size_t n = strlen(prefix);
    if (strncasecmp(key, prefix, n) != 0 || !isdigit((unsigned char)key[n]) || key[n + 1] != 0) {
        return -1;
    }
    int bus = key[n] - '0';
    return bus < CANBUS_NUM_BUSES ? bus : -1;
}

static void cmd_cansend(int bus, char *val)
{
    can_msg_t m = {.bus = (uint8_t)bus};
    char *save = NULL;
    char *tok = strtok_r(val, ",", &save);
    if (tok == NULL) {
        goto bad;
    }
    unsigned long id = strtoul(tok, NULL, 0);
    m.extended = id > 0x7FF;
    m.id = (uint32_t)(id & 0x1FFFFFFF);
    tok = strtok_r(NULL, ",", &save);
    if (tok == NULL) {
        goto bad;
    }
    long len = strtol(tok, NULL, 0);
    if (len < 0 || len > 8) {
        goto bad;
    }
    m.len = (uint8_t)len;
    for (int i = 0; i < m.len; i++) {
        tok = strtok_r(NULL, ",", &save);
        if (tok == NULL) {
            goto bad;
        }
        m.data[i] = (uint8_t)strtoul(tok, NULL, 0);
    }
    con_printf(canbus_send(&m) ? "Sent\r\n" : "Send failed (bus stopped, listen-only or busy)\r\n");
    return;
bad:
    con_printf("Usage: CANSEND%d=ID,LEN,B0,B1,...\r\n", bus);
}

static void handle_config(char *line)
{
    char *eq = strchr(line, '=');
    *eq = 0;
    char *key = line;
    char *val = eq + 1;
    long num = strtol(val, NULL, 0);
    int bus;
    bool bus_changed = false;

    if ((bus = bus_suffix(key, "CANSEND")) >= 0) {
        cmd_cansend(bus, val);
        return;
    } else if ((bus = bus_suffix(key, "CANEN")) >= 0) {
        g_settings.bus[bus].enabled = num != 0;
        bus_changed = true;
    } else if ((bus = bus_suffix(key, "CANSPEED")) >= 0) {
        if (num < 5000 || num > 1000000) {
            con_printf("CANSPEED must be 5000..1000000\r\n");
            return;
        }
        g_settings.bus[bus].bitrate = (uint32_t)num;
        bus_changed = true;
    } else if ((bus = bus_suffix(key, "CANLISTENONLY")) >= 0) {
        g_settings.bus[bus].listen_only = num != 0;
        bus_changed = true;
    } else if (!strcasecmp(key, "BINSERIAL")) {
        g_settings.binary_serial = num != 0;
        s_gvret.binary = g_settings.binary_serial;
    } else if (!strcasecmp(key, "CONSOLECAN")) {
        g_settings.console_can = num != 0;
    } else if (!strcasecmp(key, "LOGLEVEL")) {
        if (num < 0 || num > 4) {
            con_printf("LOGLEVEL must be 0..4\r\n");
            return;
        }
        g_settings.log_level = (uint8_t)num;
        apply_log_level();
    } else {
        con_printf("Unknown setting %s\r\n", key);
        return;
    }

    if (bus_changed) {
        esp_err_t err = canbus_configure(bus, &g_settings.bus[bus]);
        if (err != ESP_OK) {
            con_printf("%s: could not apply (%s)\r\n", canbus_name(bus), esp_err_to_name(err));
        }
    }
    esp_err_t err = settings_save();
    con_printf(err == ESP_OK ? "OK\r\n" : "Save failed\r\n");
}

static void handle_line(char *line, size_t len)
{
    line[len] = 0;

    if (len == 1 && (line[0] == 'h' || line[0] == 'H' || line[0] == '?')) {
        print_help();
    } else if (strchr(line, '=') != NULL) {
        handle_config(line);
    } else if (!strcasecmp(line, "STATUS")) {
        print_status();
    } else if (!strcasecmp(line, "FACTORYRESET")) {
        con_printf(settings_factory_reset() == ESP_OK ? "Settings erased; REBOOT to apply defaults\r\n"
                                                      : "Erase failed\r\n");
    } else if (!strcasecmp(line, "REBOOT")) {
        con_printf("Rebooting\r\n");
        vTaskDelay(pdMS_TO_TICKS(100));
        esp_restart();
    } else {
        bool was_open = s_slcan.open;
        slcan_handle_line(&s_slcan, line, len);
        if (!was_open && s_slcan.open) {
            s_gvret.binary = false; /* slcan now owns the frame stream */
        }
    }
}

static void feed_byte(uint8_t b)
{
    if (gvret_feed(&s_gvret, b)) {
        if (s_gvret.binary && s_slcan.open) {
            slcan_detach(&s_slcan); /* host switched to GVRET (0xE7) */
        }
        return;
    }

    if (b == '\r' || b == '\n') {
        if (s_line_len > 0 && !s_line_overflow) {
            handle_line(s_line, s_line_len);
        }
        s_line_len = 0;
        s_line_overflow = false;
    } else if (b >= 0x20 && b < 0x7F) {
        if (s_line_len < PORT_LINE_MAX) {
            s_line[s_line_len++] = (char)b;
        } else {
            s_line_overflow = true;
        }
    }
    /* Other control bytes (e.g. GVRET's trailing 0x00 after bus setup) are ignored. */
}

/* ---------------------------------------------------------------- tasks */

static void rx_task(void *arg)
{
    uint8_t buf[64];
    for (;;) {
        int n = link_read(buf, sizeof(buf), portMAX_DELAY);
        for (int i = 0; i < n; i++) {
            feed_byte(buf[i]);
        }
    }
}

static size_t encode_frame(const can_msg_t *m, uint8_t *out, size_t cap)
{
    if (s_slcan.open) {
        return slcan_encode(&s_slcan, m, (char *)out, cap);
    }
    if (s_gvret.binary) {
        return gvret_encode_binary(m, out, cap);
    }
    if (g_settings.console_can) {
        return gvret_encode_text(m, (char *)out, cap);
    }
    return 0;
}

/* Forward received frames to the host. Frames that arrive together are
 * batched into one write, so under load USB packets fill up naturally while a
 * lone frame still goes out immediately. */
static void router_task(void *arg)
{
    static uint8_t buf[ROUTER_BUF];
    for (;;) {
        can_msg_t m;
        if (!canbus_receive(&m, portMAX_DELAY)) {
            continue;
        }
        size_t n = 0;
        do {
            n += encode_frame(&m, buf + n, sizeof(buf) - n);
            if (sizeof(buf) - n < GVRET_MAX_FRAME_BYTES) {
                break;
            }
        } while (canbus_receive(&m, 0));
        link_write(buf, n);
    }
}

esp_err_t port_start(void)
{
    apply_log_level();
    gvret_init(&s_gvret, &s_host);
    s_gvret.binary = g_settings.binary_serial;
    slcan_init(&s_slcan, &s_host, SLCAN_BUS);

    if (xTaskCreatePinnedToCore(router_task, "router", 4096, NULL, ROUTER_TASK_PRIO, NULL, PORT_CORE) != pdPASS ||
        xTaskCreatePinnedToCore(rx_task, "port_rx", 4096, NULL, RX_TASK_PRIO, NULL, PORT_CORE) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}
