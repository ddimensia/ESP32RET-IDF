/*
 * CAN bus layer for the ESP32-CAN-X2.
 *
 * Both controllers are driven through the esp_twai node API:
 *   bus 0: on-chip TWAI (twai_new_node_onchip)
 *   bus 1: MCP2515 over SPI (espressif/esp_twai_mcp2515)
 *
 * Threading model
 * ---------------
 * One control task, pinned to CANBUS_CORE, makes every twai_node_* call. The
 * GPIO ISR service, and therefore the MCP2515 ISR, is installed from that task,
 * so it lives on the same core.
 *
 * This matters because esp_twai_mcp2515 v0.1.0 does SPI polling transactions
 * both in its GPIO ISR and in task context (transmit, get_info, recover). If
 * the ISR preempts a task-side transaction, its own SPI call fails with
 * ESP_ERR_INVALID_STATE and it returns without clearing CANINTF. INT then
 * stays low, and with the component's falling-edge trigger no new edge ever
 * arrives, so bus 1 stops receiving. To prevent that:
 *   - task-side calls into the MCP2515 node are bracketed by
 *     gpio_intr_disable/enable of the INT pin (mcp_guard_*). Since the ISR runs
 *     on the same core, it cannot already be running while we hold the guard;
 *   - INT is switched to level-triggered after the node is created, so an
 *     interrupt that arrives while the guard is held fires as soon as the guard
 *     is released instead of being lost.
 *
 * TX frames are passed to the driver by pointer and must stay valid until
 * on_tx_done, so each bus has a small pool of TX slots that are recycled from
 * the tx-done callback.
 */
#include "canbus.h"

#include <stdatomic.h>
#include <stddef.h>
#include <string.h>

#include "board.h"
#include "esp_attr.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_twai.h"
#include "esp_twai_mcp2515.h"
#include "esp_twai_onchip.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char *TAG = "canbus";

#define CANBUS_CORE           1
#define CTL_TASK_PRIO         (configMAX_PRIORITIES - 3)
#define CTL_TASK_STACK        4096
#define RX_QUEUE_LEN          512
#define REQ_QUEUE_LEN         64
#define TX_SLOTS              16
#define TX_SLOT_WAIT_MS       5
#define POLL_INTERVAL_US      (100 * 1000)
#define BUSOFF_RECOVER_US     (1000 * 1000)

typedef struct {
    twai_frame_t frame;
    uint8_t data[8];
} tx_slot_t;

typedef struct {
    const char *name;
    uint8_t index;
    bool is_mcp;
    bool running;
    twai_node_handle_t node;
    canbus_cfg_t cfg;
    tx_slot_t slots[TX_SLOTS];
    QueueHandle_t free_slots;   /* uint8_t slot indices */
    volatile canbus_status_t st;
    atomic_uint events;
    int64_t busoff_since_us;    /* 0 = not bus-off */
} bus_t;

typedef enum { REQ_SEND, REQ_CONFIG } req_type_t;

typedef struct {
    req_type_t type;
    union {
        can_msg_t msg;
        struct {
            int bus;
            canbus_cfg_t cfg;
        } config;
    };
} req_t;

static bus_t s_bus[CANBUS_NUM_BUSES] = {
    {.name = "CAN0", .index = 0, .is_mcp = false},
    {.name = "CAN1", .index = 1, .is_mcp = true},
};

static QueueHandle_t s_rx_q;
static QueueHandle_t s_req_q;
static SemaphoreHandle_t s_cfg_lock;  /* one configure request at a time */
static SemaphoreHandle_t s_cfg_done;
static esp_err_t s_cfg_result;
static portMUX_TYPE s_cfg_mux = portMUX_INITIALIZER_UNLOCKED;
static bool s_started;

/* ------------------------------------------------------------------ helpers */

static canbus_state_t map_state(twai_error_state_t s)
{
    switch (s) {
    case TWAI_ERROR_ACTIVE:
        return CANBUS_STATE_ERROR_ACTIVE;
    case TWAI_ERROR_WARNING:
        return CANBUS_STATE_ERROR_WARNING;
    case TWAI_ERROR_PASSIVE:
        return CANBUS_STATE_ERROR_PASSIVE;
    default:
        return CANBUS_STATE_BUS_OFF;
    }
}

static inline void mcp_guard_enter(bus_t *b)
{
    if (b->is_mcp) {
        gpio_intr_disable(BOARD_MCP2515_INT_GPIO);
    }
}

static inline void mcp_guard_exit(bus_t *b)
{
    if (b->is_mcp) {
        gpio_intr_enable(BOARD_MCP2515_INT_GPIO);
    }
}

static void reset_tx_slots(bus_t *b)
{
    xQueueReset(b->free_slots);
    for (uint8_t i = 0; i < TX_SLOTS; i++) {
        xQueueSend(b->free_slots, &i, 0);
    }
}

/* -------------------------------------------------------- ISR callbacks */

static bool IRAM_ATTR on_rx_done(twai_node_handle_t node, const twai_rx_done_event_data_t *edata, void *ctx)
{
    bus_t *b = ctx;
    uint8_t buf[8];
    twai_frame_t f = {.buffer = buf, .buffer_len = sizeof(buf)};
    if (twai_node_receive_from_isr(node, &f) != ESP_OK) {
        return false;
    }

    can_msg_t m = {
        .timestamp_us = f.header.timestamp ? f.header.timestamp : (uint64_t)esp_timer_get_time(),
        .id = f.header.id,
        .bus = b->index,
        .len = f.header.dlc > 8 ? 8 : (uint8_t)f.header.dlc,
        .extended = f.header.ide,
        .rtr = f.header.rtr,
    };
    if (!m.rtr) {
        memcpy(m.data, buf, m.len);
    }

    BaseType_t woken = pdFALSE;
    if (xQueueSendFromISR(s_rx_q, &m, &woken) == pdTRUE) {
        b->st.rx_frames++;
    } else {
        b->st.rx_dropped++;
        atomic_fetch_or(&b->events, CANBUS_EVT_RX_OVERRUN);
    }
    return woken == pdTRUE;
}

static bool IRAM_ATTR on_tx_done(twai_node_handle_t node, const twai_tx_done_event_data_t *edata, void *ctx)
{
    bus_t *b = ctx;
    if (edata->is_tx_success) {
        b->st.tx_frames++;
    } else {
        b->st.tx_failed++;
    }
    if (edata->done_tx_frame == NULL) {
        return false;
    }
    const tx_slot_t *slot = (const tx_slot_t *)((const char *)edata->done_tx_frame - offsetof(tx_slot_t, frame));
    ptrdiff_t idx = slot - b->slots;
    if (idx < 0 || idx >= TX_SLOTS) {
        return false;
    }
    uint8_t i = (uint8_t)idx;
    BaseType_t woken = pdFALSE;
    xQueueSendFromISR(b->free_slots, &i, &woken);
    return woken == pdTRUE;
}

static bool IRAM_ATTR on_state_change(twai_node_handle_t node, const twai_state_change_event_data_t *edata, void *ctx)
{
    bus_t *b = ctx;
    b->st.state = map_state(edata->new_sta);
    return false;
}

static bool IRAM_ATTR on_error(twai_node_handle_t node, const twai_error_event_data_t *edata, void *ctx)
{
    bus_t *b = ctx;
    if (edata->err_flags.arb_lost) {
        b->st.arb_lost++;
        atomic_fetch_or(&b->events, CANBUS_EVT_ARB_LOST);
    } else {
        b->st.bus_errors++;
        atomic_fetch_or(&b->events, CANBUS_EVT_BUS_ERROR);
    }
    return false;
}

/* ---------------------------------------------------- node lifecycle */

static esp_err_t create_node(bus_t *b, const canbus_cfg_t *cfg, uint16_t sp_permill)
{
    if (!b->is_mcp) {
        twai_onchip_node_config_t c = {
            .io_cfg = {
                .tx = BOARD_TWAI_TX_GPIO,
                .rx = BOARD_TWAI_RX_GPIO,
                .quanta_clk_out = GPIO_NUM_NC,
                .bus_off_indicator = GPIO_NUM_NC,
            },
            .bit_timing = {.bitrate = cfg->bitrate, .sp_permill = sp_permill},
            .timestamp_resolution_hz = 1000000,
            .fail_retry_cnt = -1,
            .tx_queue_depth = TX_SLOTS,
            .flags.enable_listen_only = cfg->listen_only,
        };
        return twai_new_node_onchip(&c, &b->node);
    }

    twai_mcp2515_node_config_t c = {
        .io_cfg = {
            .int_gpio = BOARD_MCP2515_INT_GPIO,
            .cs_gpio = BOARD_MCP2515_CS_GPIO,
        },
        .spi_clock_hz = BOARD_MCP2515_SPI_HZ,
        .oscillator_hz = BOARD_MCP2515_OSC_HZ,
        .bit_timing = {.bitrate = cfg->bitrate, .sp_permill = sp_permill},
        .fail_retry_cnt = -1,
        .timestamp_resolution_hz = 1000000,
        .tx_queue_depth = TX_SLOTS,
        .flags.enable_listen_only = cfg->listen_only,
    };
    esp_err_t err = twai_new_node_mcp2515(BOARD_MCP2515_SPI_HOST, &c, &b->node);
    if (err == ESP_OK) {
        /* See file header: level trigger so a held-off interrupt is not lost. */
        gpio_set_intr_type(BOARD_MCP2515_INT_GPIO, GPIO_INTR_LOW_LEVEL);
    }
    return err;
}

static void stop_node(bus_t *b)
{
    if (b->node == NULL) {
        return;
    }
    if (b->is_mcp) {
        /* Mask INT first: once the handler is removed, a level interrupt on a
         * low INT line would otherwise fire forever on this core. */
        gpio_intr_disable(BOARD_MCP2515_INT_GPIO);
    }
    /* Fails harmlessly if the node is bus-off (the driver treats that as disabled). */
    twai_node_disable(b->node);
    esp_err_t err = twai_node_delete(b->node);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "%s: delete failed: %s", b->name, esp_err_to_name(err));
    }
    b->node = NULL;
    b->running = false;
    b->busoff_since_us = 0;
    b->st.state = CANBUS_STATE_STOPPED;
    reset_tx_slots(b);
}

static esp_err_t start_node(bus_t *b, const canbus_cfg_t *cfg)
{
    /* 87.5% sample point (CiA recommendation) up to 800k, 75% at 1M. */
    uint16_t sp = cfg->bitrate >= 1000000 ? 750 : 875;
    esp_err_t err = create_node(b, cfg, sp);
    if (err == ESP_ERR_INVALID_ARG || err == ESP_ERR_NOT_SUPPORTED) {
        ESP_LOGW(TAG, "%s: %lu bps @ %u permill not achievable, trying driver default sample point",
                 b->name, (unsigned long)cfg->bitrate, sp);
        err = create_node(b, cfg, 0);
    }
    ESP_RETURN_ON_ERROR(err, TAG, "%s: create node failed", b->name);

    const twai_event_callbacks_t cbs = {
        .on_rx_done = on_rx_done,
        .on_tx_done = on_tx_done,
        .on_state_change = on_state_change,
        .on_error = on_error,
    };
    err = twai_node_register_event_callbacks(b->node, &cbs, b);
    if (err == ESP_OK) {
        err = twai_node_enable(b->node);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "%s: enable failed: %s", b->name, esp_err_to_name(err));
        twai_node_delete(b->node);
        b->node = NULL;
        return err;
    }
    b->running = true;
    b->st.state = CANBUS_STATE_ERROR_ACTIVE;
    ESP_LOGI(TAG, "%s: started at %lu bps%s", b->name, (unsigned long)cfg->bitrate,
             cfg->listen_only ? " (listen only)" : "");
    return ESP_OK;
}

static esp_err_t apply_config(bus_t *b, const canbus_cfg_t *cfg)
{
    if (cfg->enabled && cfg->bitrate == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (b->running == cfg->enabled &&
        (!cfg->enabled || (b->cfg.bitrate == cfg->bitrate && b->cfg.listen_only == cfg->listen_only))) {
        /* Nothing that needs a restart changed: don't bounce the bus. */
        taskENTER_CRITICAL(&s_cfg_mux);
        b->cfg = *cfg;
        taskEXIT_CRITICAL(&s_cfg_mux);
        return ESP_OK;
    }

    stop_node(b);
    esp_err_t err = cfg->enabled ? start_node(b, cfg) : ESP_OK;

    taskENTER_CRITICAL(&s_cfg_mux);
    b->cfg = *cfg;
    if (err != ESP_OK) {
        b->cfg.enabled = false;
    }
    taskEXIT_CRITICAL(&s_cfg_mux);

    if (!cfg->enabled) {
        ESP_LOGI(TAG, "%s: stopped", b->name);
    }
    return err;
}

/* ---------------------------------------------------- control task */

static void do_send(const can_msg_t *m)
{
    if (m->bus >= CANBUS_NUM_BUSES) {
        return;
    }
    bus_t *b = &s_bus[m->bus];
    if (!b->running || b->cfg.listen_only) {
        b->st.tx_dropped++;
        return;
    }

    uint8_t idx;
    if (xQueueReceive(b->free_slots, &idx, pdMS_TO_TICKS(TX_SLOT_WAIT_MS)) != pdTRUE) {
        b->st.tx_dropped++;
        atomic_fetch_or(&b->events, CANBUS_EVT_TX_OVERRUN);
        return;
    }

    tx_slot_t *slot = &b->slots[idx];
    uint8_t len = m->len > 8 ? 8 : m->len;
    memset(&slot->frame, 0, sizeof(slot->frame));
    memcpy(slot->data, m->data, len);
    slot->frame.header.id = m->id;
    slot->frame.header.ide = m->extended;
    slot->frame.header.rtr = m->rtr;
    slot->frame.header.dlc = len;
    slot->frame.buffer = slot->data;
    slot->frame.buffer_len = m->rtr ? 0 : len;

    mcp_guard_enter(b);
    esp_err_t err = twai_node_transmit(b->node, &slot->frame, 0);
    mcp_guard_exit(b);

    if (err != ESP_OK) {
        xQueueSend(b->free_slots, &idx, 0);
        b->st.tx_dropped++;
        atomic_fetch_or(&b->events, CANBUS_EVT_TX_OVERRUN);
    }
}

static void poll_buses(int64_t now)
{
    for (int i = 0; i < CANBUS_NUM_BUSES; i++) {
        bus_t *b = &s_bus[i];
        if (!b->running) {
            continue;
        }
        twai_node_status_t status;
        twai_node_record_t record;
        mcp_guard_enter(b);
        esp_err_t err = twai_node_get_info(b->node, &status, &record);
        mcp_guard_exit(b);
        if (err != ESP_OK) {
            continue;
        }
        b->st.state = map_state(status.state);
        b->st.tec = status.tx_error_count;
        b->st.rec = status.rx_error_count;

        if (status.state != TWAI_ERROR_BUS_OFF) {
            b->busoff_since_us = 0;
        } else if (b->busoff_since_us == 0) {
            b->busoff_since_us = now;
        } else if (now - b->busoff_since_us >= BUSOFF_RECOVER_US) {
            ESP_LOGW(TAG, "%s: bus-off, starting recovery", b->name);
            mcp_guard_enter(b);
            twai_node_recover(b->node);
            mcp_guard_exit(b);
            b->st.recoveries++;
            b->busoff_since_us = now; /* retry every second while still bus-off */
        }
    }
}

typedef struct {
    const canbus_cfg_t *initial;
    SemaphoreHandle_t ready;
    esp_err_t result;
} ctl_init_t;

static esp_err_t hw_init(void)
{
    spi_bus_config_t spi = {
        .sclk_io_num = BOARD_MCP2515_SCLK_GPIO,
        .mosi_io_num = BOARD_MCP2515_MOSI_GPIO,
        .miso_io_num = BOARD_MCP2515_MISO_GPIO,
        .quadwp_io_num = GPIO_NUM_NC,
        .quadhd_io_num = GPIO_NUM_NC,
        .max_transfer_sz = 32,
    };
    /* Transfers are at most 15 bytes and use the polling API: no DMA needed. */
    ESP_RETURN_ON_ERROR(spi_bus_initialize(BOARD_MCP2515_SPI_HOST, &spi, SPI_DMA_DISABLED), TAG, "spi init");

    /* Installed from this task so the GPIO ISR (and the MCP2515 ISR) run on CANBUS_CORE. */
    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }
    return ESP_OK;
}

static void ctl_task(void *arg)
{
    ctl_init_t *init = arg;
    init->result = hw_init();
    if (init->result == ESP_OK) {
        for (int i = 0; i < CANBUS_NUM_BUSES; i++) {
            /* A bus that fails to start is reported but doesn't stop the other one. */
            apply_config(&s_bus[i], &init->initial[i]);
        }
    }
    s_started = (init->result == ESP_OK);
    xSemaphoreGive(init->ready);
    if (init->result != ESP_OK) {
        vTaskDelete(NULL);
        return;
    }

    int64_t last_poll = 0;
    for (;;) {
        req_t r;
        if (xQueueReceive(s_req_q, &r, pdMS_TO_TICKS(POLL_INTERVAL_US / 1000)) == pdTRUE) {
            if (r.type == REQ_SEND) {
                do_send(&r.msg);
            } else {
                s_cfg_result = apply_config(&s_bus[r.config.bus], &r.config.cfg);
                xSemaphoreGive(s_cfg_done);
            }
        }
        int64_t now = esp_timer_get_time();
        if (now - last_poll >= POLL_INTERVAL_US) {
            last_poll = now;
            poll_buses(now);
        }
    }
}

/* ------------------------------------------------------------ public API */

esp_err_t canbus_start(const canbus_cfg_t initial[CANBUS_NUM_BUSES])
{
    s_rx_q = xQueueCreate(RX_QUEUE_LEN, sizeof(can_msg_t));
    s_req_q = xQueueCreate(REQ_QUEUE_LEN, sizeof(req_t));
    s_cfg_lock = xSemaphoreCreateMutex();
    s_cfg_done = xSemaphoreCreateBinary();
    ESP_RETURN_ON_FALSE(s_rx_q && s_req_q && s_cfg_lock && s_cfg_done, ESP_ERR_NO_MEM, TAG, "no mem");

    for (int i = 0; i < CANBUS_NUM_BUSES; i++) {
        s_bus[i].free_slots = xQueueCreate(TX_SLOTS, sizeof(uint8_t));
        ESP_RETURN_ON_FALSE(s_bus[i].free_slots, ESP_ERR_NO_MEM, TAG, "no mem");
        reset_tx_slots(&s_bus[i]);
        s_bus[i].cfg = initial[i];
        s_bus[i].cfg.enabled = false; /* becomes true once actually started */
    }

    ctl_init_t init = {.initial = initial, .ready = xSemaphoreCreateBinary()};
    ESP_RETURN_ON_FALSE(init.ready, ESP_ERR_NO_MEM, TAG, "no mem");
    BaseType_t ok = xTaskCreatePinnedToCore(ctl_task, "can_ctl", CTL_TASK_STACK, &init, CTL_TASK_PRIO, NULL, CANBUS_CORE);
    if (ok != pdPASS) {
        vSemaphoreDelete(init.ready);
        return ESP_ERR_NO_MEM;
    }
    xSemaphoreTake(init.ready, portMAX_DELAY);
    vSemaphoreDelete(init.ready);
    return init.result;
}

const char *canbus_name(int bus)
{
    return (bus >= 0 && bus < CANBUS_NUM_BUSES) ? s_bus[bus].name : "?";
}

esp_err_t canbus_configure(int bus, const canbus_cfg_t *cfg)
{
    if (bus < 0 || bus >= CANBUS_NUM_BUSES || cfg == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_started) {
        return ESP_ERR_INVALID_STATE;
    }
    req_t r = {.type = REQ_CONFIG, .config = {.bus = bus, .cfg = *cfg}};
    xSemaphoreTake(s_cfg_lock, portMAX_DELAY);
    xQueueSend(s_req_q, &r, portMAX_DELAY);
    xSemaphoreTake(s_cfg_done, portMAX_DELAY);
    esp_err_t result = s_cfg_result;
    xSemaphoreGive(s_cfg_lock);
    return result;
}

void canbus_get_config(int bus, canbus_cfg_t *cfg)
{
    if (bus < 0 || bus >= CANBUS_NUM_BUSES) {
        memset(cfg, 0, sizeof(*cfg));
        return;
    }
    taskENTER_CRITICAL(&s_cfg_mux);
    *cfg = s_bus[bus].cfg;
    taskEXIT_CRITICAL(&s_cfg_mux);
}

bool canbus_send(const can_msg_t *msg)
{
    if (msg->bus >= CANBUS_NUM_BUSES || !s_started) {
        return false;
    }
    req_t r = {.type = REQ_SEND, .msg = *msg};
    if (xQueueSend(s_req_q, &r, 0) != pdTRUE) {
        s_bus[msg->bus].st.tx_dropped++;
        atomic_fetch_or(&s_bus[msg->bus].events, CANBUS_EVT_TX_OVERRUN);
        return false;
    }
    return true;
}

bool canbus_receive(can_msg_t *msg, TickType_t wait)
{
    if (s_rx_q == NULL) {
        vTaskDelay(wait == portMAX_DELAY ? pdMS_TO_TICKS(1000) : wait);
        return false;
    }
    return xQueueReceive(s_rx_q, msg, wait) == pdTRUE;
}

void canbus_get_status(int bus, canbus_status_t *status)
{
    if (bus < 0 || bus >= CANBUS_NUM_BUSES) {
        memset(status, 0, sizeof(*status));
        return;
    }
    memcpy(status, (const void *)&s_bus[bus].st, sizeof(*status));
}

uint32_t canbus_take_events(int bus)
{
    if (bus < 0 || bus >= CANBUS_NUM_BUSES) {
        return 0;
    }
    return atomic_exchange(&s_bus[bus].events, 0);
}
