#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "hw_config.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    COIL_DIR_STOP = 0,
    COIL_DIR_FORWARD,
    COIL_DIR_REVERSE,
} coil_dir_t;

typedef enum {
    COIL_MODE_MANUAL = 0,
    COIL_MODE_CLOSEDLOOP,
    COIL_MODE_WAVE_SINE,
    COIL_MODE_WAVE_TRI,
} coil_mode_t;

typedef enum {
    COIL_FAULT_NONE = 0,
    COIL_FAULT_OVERCURRENT,
    COIL_FAULT_I2C_PWM,      // PCA9685 write failed
    COIL_FAULT_I2C_SHUNT,    // per-coil INA228 read failed
    COIL_FAULT_I2C_BTS,      // ADS7828 read failed
} coil_fault_t;

// Everything the GUI needs to show for one coil, refreshed every service tick.
typedef struct {
    uint8_t      id;
    bool         enabled;        // software EN gate -- see README "per-coil EN" section
    coil_mode_t  mode;
    coil_dir_t   dir;
    float        duty_pct;       // 0.00..100.00, last applied magnitude (PCA9685 is 12-bit -- ~0.024%/step -- so
                                  // float input has real resolution to use, even though the GUI shows 2 decimals)
    float        current_sp_a;   // CLOSEDLOOP/WAVE setpoint, signed
    float        i_shunt_a;      // R_shunt + INA228 -- precision source
    float        i_bts_a;        // BTS7960 native IS pin via ADS7828 -- cross-check source
    coil_fault_t fault;
    float        i_limit_a;
    float        pi_kp, pi_ki;
    // Waveform config
    bool         wave_is_tri;    // false = sine
    float        wave_amp_a, wave_freq_hz, wave_offset_a;
    bool         wave_running;
    // BTS-native current calibration (simple offset+scale) -- see README:
    // this is here specifically because IS-pin-derived current is known to
    // need per-unit calibration against a trusted reference (R_shunt/INA228
    // in this case) before it can be trusted quantitatively.
    float        bts_cal_scale;   // multiplies the raw ADS7828-derived amps
    float        bts_cal_offset;  // then adds this, in amps
} coil_state_t;

esp_err_t coil_subsystem_init(void);

// Runs one full 21-coil service pass: reads both current sources for every
// coil, checks the overcurrent trip (against i_shunt_a -- see README on why
// the shunt/INA228 path is treated as the trustworthy one for safety),
// steps the PI controller / waveform generator for coils in those modes,
// and applies any resulting PCA9685 duty changes. Call this periodically
// from a FreeRTOS task (see main.c).
void coil_service_tick(void);

// --- Commands, all validated + EN-gated inside coil.c ---------------------
esp_err_t coil_set_enabled(uint8_t id, bool enabled);
esp_err_t coil_set_mode(uint8_t id, coil_mode_t mode);
esp_err_t coil_set_manual(uint8_t id, coil_dir_t dir, float duty_pct);
esp_err_t coil_stop(uint8_t id);
esp_err_t coil_set_current_sp(uint8_t id, float amps);
esp_err_t coil_set_pi_gains(uint8_t id, float kp, float ki);
esp_err_t coil_set_ilimit(uint8_t id, float amps);
esp_err_t coil_set_wave(uint8_t id, bool is_tri, float amp_a, float freq_hz, float offset_a);
esp_err_t coil_wave_start(uint8_t id);
esp_err_t coil_wave_stop(uint8_t id);
esp_err_t coil_set_bts_cal(uint8_t id, float scale, float offset);
esp_err_t coil_clear_fault(uint8_t id);

esp_err_t coil_group_set_freq(coil_group_t group, float freq_hz);
esp_err_t coil_group_set_enabled(coil_group_t group, bool enabled);   // drives the PCA9685 OE pin (real hardware disable, whole group)

// Read-only snapshot for GUI/telemetry. Returns NULL if id out of range.
const coil_state_t *coil_get_state(uint8_t id);

// Last measured full-cycle service time, ms -- exposes real achievable
// telemetry/waveform update rate given all 21 coils share one I2C bus
// (see README "PWM frequency reality" / waveform fidelity notes).
uint32_t coil_last_cycle_ms(void);

#ifdef __cplusplus
}
#endif
