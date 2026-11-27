/*
 * ESP32RET for the Autosport Labs ESP32-CAN-X2, on plain ESP-IDF.
 *
 * Based on ESP32RET by Collin Kidder et al. (MIT License).
 */
#include "canbus.h"
#include "esp_log.h"
#include "link.h"
#include "port.h"
#include "settings.h"

static const char *TAG = "main";

void app_main(void)
{
    ESP_ERROR_CHECK(settings_load());
    ESP_ERROR_CHECK(link_init());

    esp_err_t err = canbus_start(g_settings.bus);
    if (err != ESP_OK) {
        /* Keep the console up so the problem can be seen (STATUS) and settings changed. */
        ESP_LOGE(TAG, "CAN hardware init failed: %s", esp_err_to_name(err));
    }

    ESP_ERROR_CHECK(port_start());
    ESP_LOGI(TAG, "ready");
}
