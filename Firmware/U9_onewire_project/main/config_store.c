#include <string.h>
#include "config_store.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_log.h"

static const char *TAG = "config_store";
static const char *NVS_NAMESPACE = "coil_thermal";
static const char *KEY_BLOB = "cfg_blob";

static void set_defaults(device_config_t *cfg)
{
    memset(cfg, 0, sizeof(*cfg));
    cfg->accuracy = ACCURACY_MAX_12BIT;      // most accurate by default
    cfg->telemetry_interval_ms = 0;          // 0 = auto: run at the computed hardware floor (fastest safe rate for all discovered sensors)
    cfg->min_interval_ms_cached = 0;         // computed at runtime once sensors are counted
    cfg->id_map_count = 0;
    cfg->group_map_count = 0;
}

esp_err_t config_store_init(device_config_t *cfg)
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
        return ESP_OK; // defaults already set above
    }

    size_t required_size = sizeof(device_config_t);
    device_config_t loaded;
    err = nvs_get_blob(h, KEY_BLOB, &loaded, &required_size);
    nvs_close(h);

    if (err == ESP_OK && required_size == sizeof(device_config_t)) {
        *cfg = loaded;
        ESP_LOGI(TAG, "Loaded saved config: accuracy=%d-bit interval=%lu ms, %u labeled sensors, %u grouped sensors",
                 cfg->accuracy, (unsigned long)cfg->telemetry_interval_ms, cfg->id_map_count, cfg->group_map_count);
    } else {
        ESP_LOGW(TAG, "Saved config unreadable/incompatible (err=0x%x) - using defaults", err);
        set_defaults(cfg);
    }
    return ESP_OK;
}

esp_err_t config_store_save(const device_config_t *cfg)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs_open (RW) failed: 0x%x", err);
        return err;
    }
    err = nvs_set_blob(h, KEY_BLOB, cfg, sizeof(device_config_t));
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

const char *config_store_find_label(const device_config_t *cfg, uint64_t rom_code)
{
    for (int i = 0; i < cfg->id_map_count; i++) {
        if (cfg->id_map[i].in_use && cfg->id_map[i].rom_code == rom_code) {
            return cfg->id_map[i].label;
        }
    }
    return NULL;
}

esp_err_t config_store_set_id(device_config_t *cfg, uint64_t rom_code, const char *label)
{
    // Update existing entry if present.
    for (int i = 0; i < cfg->id_map_count; i++) {
        if (cfg->id_map[i].in_use && cfg->id_map[i].rom_code == rom_code) {
            strncpy(cfg->id_map[i].label, label, CFG_LABEL_MAX_LEN - 1);
            cfg->id_map[i].label[CFG_LABEL_MAX_LEN - 1] = '\0';
            return ESP_OK;
        }
    }
    // Otherwise append a new entry.
    if (cfg->id_map_count >= CFG_MAX_SENSORS) {
        return ESP_ERR_NO_MEM;
    }
    sensor_id_entry_t *e = &cfg->id_map[cfg->id_map_count++];
    e->rom_code = rom_code;
    strncpy(e->label, label, CFG_LABEL_MAX_LEN - 1);
    e->label[CFG_LABEL_MAX_LEN - 1] = '\0';
    e->in_use = true;
    return ESP_OK;
}

const char *config_store_find_group(const device_config_t *cfg, uint64_t rom_code)
{
    for (int i = 0; i < cfg->group_map_count; i++) {
        if (cfg->group_map[i].in_use && cfg->group_map[i].rom_code == rom_code) {
            return cfg->group_map[i].group;
        }
    }
    return NULL;
}

esp_err_t config_store_set_group(device_config_t *cfg, uint64_t rom_code, const char *group)
{
    // Update existing entry if present.
    for (int i = 0; i < cfg->group_map_count; i++) {
        if (cfg->group_map[i].in_use && cfg->group_map[i].rom_code == rom_code) {
            strncpy(cfg->group_map[i].group, group, CFG_GROUP_MAX_LEN - 1);
            cfg->group_map[i].group[CFG_GROUP_MAX_LEN - 1] = '\0';
            return ESP_OK;
        }
    }
    // Otherwise append a new entry.
    if (cfg->group_map_count >= CFG_MAX_SENSORS) {
        return ESP_ERR_NO_MEM;
    }
    sensor_group_entry_t *e = &cfg->group_map[cfg->group_map_count++];
    e->rom_code = rom_code;
    strncpy(e->group, group, CFG_GROUP_MAX_LEN - 1);
    e->group[CFG_GROUP_MAX_LEN - 1] = '\0';
    e->in_use = true;
    return ESP_OK;
}
