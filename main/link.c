#include "link.h"

#include "driver/usb_serial_jtag.h"
#include "esp_check.h"
#include "freertos/semphr.h"

static const char *TAG = "link";

/* Large TX buffer to ride out host scheduling hiccups at high bus load. */
#define LINK_TX_BUF 16384
#define LINK_RX_BUF 2048

static SemaphoreHandle_t s_tx_lock;
static volatile uint32_t s_dropped;

esp_err_t link_init(void)
{
    s_tx_lock = xSemaphoreCreateMutex();
    ESP_RETURN_ON_FALSE(s_tx_lock, ESP_ERR_NO_MEM, TAG, "no mem");
    usb_serial_jtag_driver_config_t cfg = {
        .tx_buffer_size = LINK_TX_BUF,
        .rx_buffer_size = LINK_RX_BUF,
    };
    return usb_serial_jtag_driver_install(&cfg);
}

void link_write(const void *data, size_t len)
{
    if (len == 0) {
        return;
    }
    xSemaphoreTake(s_tx_lock, portMAX_DELAY);
    int n = usb_serial_jtag_write_bytes(data, len, 0);
    xSemaphoreGive(s_tx_lock);
    if (n <= 0) {
        s_dropped++;
    }
}

int link_read(uint8_t *buf, size_t len, TickType_t wait)
{
    return usb_serial_jtag_read_bytes(buf, len, wait);
}

uint32_t link_dropped_writes(void)
{
    return s_dropped;
}
