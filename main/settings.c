#include "settings.h"

#include <stdio.h>

#include "esp_check.h"
#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"

static const char *TAG = "settings";
static const char *NVS_NS = "esp32ret";

settings_t g_settings;

static void set_defaults(settings_t *s)
{
    for (int i = 0; i < CANBUS_NUM_BUSES; i++) {
        s->bus[i] = (canbus_cfg_t){.enabled = true, .listen_only = false, .bitrate = 500000};
    }
    s->binary_serial = false;
    s->console_can = false;
    s->log_level = 1;
}

static void key(char *buf, size_t len, int bus, const char *suffix)
{
    snprintf(buf, len, "c%d%s", bus, suffix);
}

esp_err_t settings_load(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "erasing NVS (%s)", esp_err_to_name(err));
        ESP_RETURN_ON_ERROR(nvs_flash_erase(), TAG, "erase");
        err = nvs_flash_init();
    }
    ESP_RETURN_ON_ERROR(err, TAG, "nvs init");

    set_defaults(&g_settings);

    nvs_handle_t h;
    err = nvs_open(NVS_NS, NVS_READONLY, &h);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return ESP_OK; /* first boot: defaults */
    }
    ESP_RETURN_ON_ERROR(err, TAG, "nvs open");

    char k[16];
    uint8_t u8;
    uint32_t u32;
    for (int i = 0; i < CANBUS_NUM_BUSES; i++) {
        key(k, sizeof(k), i, "en");
        if (nvs_get_u8(h, k, &u8) == ESP_OK) {
            g_settings.bus[i].enabled = u8;
        }
        key(k, sizeof(k), i, "lo");
        if (nvs_get_u8(h, k, &u8) == ESP_OK) {
            g_settings.bus[i].listen_only = u8;
        }
        key(k, sizeof(k), i, "br");
        if (nvs_get_u32(h, k, &u32) == ESP_OK && u32 > 0) {
            g_settings.bus[i].bitrate = u32;
        }
    }
    if (nvs_get_u8(h, "binserial", &u8) == ESP_OK) {
        g_settings.binary_serial = u8;
    }
    if (nvs_get_u8(h, "consolecan", &u8) == ESP_OK) {
        g_settings.console_can = u8;
    }
    if (nvs_get_u8(h, "loglevel", &u8) == ESP_OK && u8 <= 4) {
        g_settings.log_level = u8;
    }
    nvs_close(h);
    return ESP_OK;
}

esp_err_t settings_save(void)
{
    nvs_handle_t h;
    ESP_RETURN_ON_ERROR(nvs_open(NVS_NS, NVS_READWRITE, &h), TAG, "nvs open");
    char k[16];
    esp_err_t err = ESP_OK;
    for (int i = 0; i < CANBUS_NUM_BUSES && err == ESP_OK; i++) {
        key(k, sizeof(k), i, "en");
        err = nvs_set_u8(h, k, g_settings.bus[i].enabled);
        key(k, sizeof(k), i, "lo");
        if (err == ESP_OK) {
            err = nvs_set_u8(h, k, g_settings.bus[i].listen_only);
        }
        key(k, sizeof(k), i, "br");
        if (err == ESP_OK) {
            err = nvs_set_u32(h, k, g_settings.bus[i].bitrate);
        }
    }
    if (err == ESP_OK) {
        err = nvs_set_u8(h, "binserial", g_settings.binary_serial);
    }
    if (err == ESP_OK) {
        err = nvs_set_u8(h, "consolecan", g_settings.console_can);
    }
    if (err == ESP_OK) {
        err = nvs_set_u8(h, "loglevel", g_settings.log_level);
    }
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    return err;
}

esp_err_t settings_factory_reset(void)
{
    nvs_handle_t h;
    ESP_RETURN_ON_ERROR(nvs_open(NVS_NS, NVS_READWRITE, &h), TAG, "nvs open");
    esp_err_t err = nvs_erase_all(h);
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    return err;
}
