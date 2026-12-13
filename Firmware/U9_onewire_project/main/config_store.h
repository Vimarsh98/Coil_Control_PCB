#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CFG_MAX_SENSORS      40   // 38 physical + headroom
#define CFG_LABEL_MAX_LEN    16
#define CFG_GROUP_MAX_LEN    16

// DS18B20 resolution == "telemetry accuracy" the user asked to control.
// Higher resolution = finer accuracy but longer conversion time.
typedef enum {
    ACCURACY_LOW_9BIT     = 9,   // +-0.5 C,   ~94 ms conversion
    ACCURACY_MED_10BIT    = 10,  // +-0.25 C,  ~188 ms conversion
    ACCURACY_HIGH_11BIT   = 11,  // +-0.125 C, ~375 ms conversion
    ACCURACY_MAX_12BIT    = 12,  // +-0.0625 C,~750 ms conversion (DS18B20 default)
} temp_accuracy_t;

// One entry in the user-defined ID matrix: physical 1-Wire ROM code <-> a
// friendly, user-chosen identifier (e.g. "COIL_00_CENTER", "RING1_C6").
typedef struct {
    uint64_t rom_code;                     // 64-bit 1-Wire ROM address (0 = unused slot)
    char     label[CFG_LABEL_MAX_LEN];     // user-defined name
    uint8_t  bus_segment;                  // which physical 1-Wire branch (0 or 1) it was found on
    bool     in_use;
} sensor_id_entry_t;

// One entry in the user-defined group matrix: physical 1-Wire ROM code <-> a
// user-chosen group name (e.g. "RING1", "COIL_TOP"). Independent of id_map --
// a sensor can have a label, a group, both, or neither.
typedef struct {
    uint64_t rom_code;                     // 64-bit 1-Wire ROM address (0 = unused slot)
    char     group[CFG_GROUP_MAX_LEN];     // user-defined group name
    bool     in_use;
} sensor_group_entry_t;

typedef struct {
    temp_accuracy_t accuracy;              // current DS18B20 resolution
    uint32_t        telemetry_interval_ms; // user-requested telemetry period
    uint32_t        min_interval_ms_cached;// last computed hardware floor, for reporting
    sensor_id_entry_t id_map[CFG_MAX_SENSORS];
    uint8_t         id_map_count;
    sensor_group_entry_t group_map[CFG_MAX_SENSORS];
    uint8_t         group_map_count;
} device_config_t;

// Loads config from NVS, or populates sane defaults if none saved yet.
esp_err_t config_store_init(device_config_t *cfg);

// Persists the given config to NVS (call after any SET_* command you want to survive reboot).
esp_err_t config_store_save(const device_config_t *cfg);

// Look up a user label for a ROM code; returns NULL if not assigned (caller should fall back
// to printing the raw hex ROM code).
const char *config_store_find_label(const device_config_t *cfg, uint64_t rom_code);

// Assign / update a label for a ROM code (does not persist by itself -- call config_store_save()).
esp_err_t config_store_set_id(device_config_t *cfg, uint64_t rom_code, const char *label);

// Look up a user group for a ROM code; returns NULL if not assigned.
const char *config_store_find_group(const device_config_t *cfg, uint64_t rom_code);

// Assign / update a group for a ROM code (does not persist by itself -- call config_store_save()).
esp_err_t config_store_set_group(device_config_t *cfg, uint64_t rom_code, const char *group);

#ifdef __cplusplus
}
#endif
