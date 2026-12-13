#include <string.h>
#include "config_store.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_log.h"

static const char *TAG = "config_store";
static const char *NVS_NAMESPACE = "coil_control_u1";
static const char *KEY_BLOB = "cfg_blob";

static void set_defaults(u1_config_t *cfg)
{
    memset(cfg, 0, sizeof(*cfg));
    cfg->led_enabled = true;   // heartbeat on by default
    for (int g = 0; g < GROUP_COUNT; g++) {
        cfg->group_freq_hz[g] = 1000.0f;   // mid-range default, see pca9685.h ceiling notes
    }
    for (int i = 0; i < COIL_COUNT; i++) {
        cfg->coils[i].mode = 0;            // COIL_MODE_MANUAL
        cfg->coils[i].i_limit_a = 10.0f;
        cfg->coils[i].pi_kp = 80.0f;
        cfg->coils[i].pi_ki = 40.0f;
        cfg->coils[i].bts_cal_scale = 1.0f;
        cfg->coils[i].bts_cal_offset = 0.0f;
    }
}

esp_err_t config_store_init(u1_config_t *cfg)
{
    set_defaults(cfg);

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS partition needs erase (err=0x%x) - erasing and retrying", err);
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    nvs_handle_t h;
    err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &h);
    if (err != ESP_OK) {
        ESP_LOGI(TAG, "No saved config found (err=0x%x) - using defaults", err);
        return ESP_OK;
    }

    size_t required_size = sizeof(u1_config_t);
    u1_config_t loaded;
    err = nvs_get_blob(h, KEY_BLOB, &loaded, &required_size);
    nvs_close(h);

    if (err == ESP_OK && required_size == sizeof(u1_config_t)) {
        *cfg = loaded;
        ESP_LOGI(TAG, "Loaded saved config for %d coils", COIL_COUNT);
    } else {
        ESP_LOGW(TAG, "Saved config unreadable/incompatible (err=0x%x) - using defaults", err);
        set_defaults(cfg);
    }
    return ESP_OK;
}

esp_err_t config_store_save(const u1_config_t *cfg)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs_open (RW) failed: 0x%x", err);
        return err;
    }
    err = nvs_set_blob(h, KEY_BLOB, cfg, sizeof(u1_config_t));
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "Config saved to NVS");
    } else {
        ESP_LOGE(TAG, "Config save failed: 0x%x", err);
    }
    return err;
}
