#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "hw_config.h"

#ifdef __cplusplus
extern "C" {
#endif

// Persisted (NVS) settings only -- deliberately a separate, smaller struct
// from coil_state_t (coil.h), which also carries live readings (currents,
// fault, direction) that should never survive a reboot as stale data.
// Note: `enabled` is intentionally NOT persisted -- every coil always boots
// OFF regardless of what it was doing before power-cycle, matching the
// "software EN gate" safety requirement (see coil.h / README).
typedef struct {
    uint8_t  mode;             // coil_mode_t
    float    i_limit_a;
    float    pi_kp, pi_ki;
    bool     wave_is_tri;
    float    wave_amp_a, wave_freq_hz, wave_offset_a;
    float    bts_cal_scale, bts_cal_offset;
} coil_persist_t;

typedef struct {
    float          group_freq_hz[GROUP_COUNT];
    coil_persist_t coils[COIL_COUNT];
    bool           led_enabled;   // status LED heartbeat, user-toggleable via LED_EN,<0|1> (see status_led.h)
} u1_config_t;

esp_err_t config_store_init(u1_config_t *cfg);     // loads from NVS, or fills sane defaults
esp_err_t config_store_save(const u1_config_t *cfg);

#ifdef __cplusplus
}
#endif
