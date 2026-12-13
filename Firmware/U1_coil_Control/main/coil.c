#include "coil.h"
#include "i2c_bus.h"
#include "pca9685.h"
#include "ina228.h"
#include "ads7828.h"
#include <math.h>
#include <string.h>
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_log.h"

static const char *TAG = "coil";

// Coil hardware constants -- CONFIRM these two before trusting absolute
// current readings; they only affect the INA228 register scaling (LSB
// size), not whether the sensor works at all.
#define COIL_SHUNT_OHMS           0.002f   // R_CS2..R_CS23, see Coil_interface.kicad_sch
#define COIL_MAX_EXPECTED_AMPS    50.0f    // headroom above BTS7960's 43A rating (sample code's SET_ILIMIT ceiling)

#define RAIL_SHUNT_OHMS           0.04f    // R_CS1 / R_CS21
#define RAIL_MAX_EXPECTED_AMPS    10.0f

// BTS-native (IS pin -> ADS7828) conversion -- PLACEHOLDER full-scale.
// The actual IS-pin sense resistor / divider lives in the "PWM_Driver"
// sub-sheet that wasn't expanded in the schematic this firmware was written
// against. Rather than guess a specific R_IS/K_ILIS pair and risk silently
// wrong absolute values, this maps the ADC's full input range to a nominal
// full-scale current, then leans on the per-coil bts_cal_scale/offset
// (coil_set_bts_cal / COIL_SET_BTS_CAL) for you to calibrate empirically
// against the trusted i_shunt_a reading on the bench -- directly for the
// accuracy problem you described with IS-pin-derived current.
#define BTS_ADC_FULLSCALE_AMPS    50.0f

#define PI_INTEGRAL_CLAMP_PCT     100.0f
#define COIL_DEADTIME_US          50       // mirrors the sample code's dead-time-on-reversal protection

static coil_state_t   s_coils[COIL_COUNT];
static ina228_dev_t    s_coil_ina228[COIL_COUNT];
static ina228_dev_t    s_rail_ina228[2];   // [0]=3.3V, [1]=5V
static double          s_wave_phase[COIL_COUNT];
static float           s_pi_integral[COIL_COUNT];
static uint32_t        s_last_cycle_ms = 0;

static coil_state_t *get_mut(uint8_t id)
{
    if (id < 1 || id > COIL_COUNT) return NULL;
    return &s_coils[id - 1];
}

const coil_state_t *coil_get_state(uint8_t id)
{
    return get_mut(id);
}

uint32_t coil_last_cycle_ms(void)
{
    return s_last_cycle_ms;
}

static i2c_segment_t coil_segment_for_group(coil_group_t g)
{
    switch (g) {
        case GROUP_A: return I2C_SEG_COIL_A;
        case GROUP_B: return I2C_SEG_COIL_B;
        default:      return I2C_SEG_COIL_C;
    }
}

// The one function that ever touches a coil's PCA9685 channels -- always
// zeros both sides first, inserts the dead-time gap only when actually
// reversing direction, then drives the requested side. Same shape as the
// reference sketch's setDriveState(), adapted from direct ledcWrite() to
// PCA9685 register writes. Caller must have already selected I2C_SEG_PWM.
static void apply_direction_duty(const coil_config_t *cc, coil_dir_t new_dir, float duty_pct, coil_dir_t *cur_dir)
{
    const group_config_t *g = &GROUP_CONFIG[cc->group];
    uint8_t rpwm_ch = hw_pca9685_rpwm_channel(cc->local_index);
    uint8_t lpwm_ch = hw_pca9685_lpwm_channel(cc->local_index);

    bool direction_changed = (new_dir != *cur_dir) && (*cur_dir != COIL_DIR_STOP) && (new_dir != COIL_DIR_STOP);

    pca9685_channel_off(g->pca9685_addr, rpwm_ch);
    pca9685_channel_off(g->pca9685_addr, lpwm_ch);

    if (direction_changed) {
        esp_rom_delay_us(COIL_DEADTIME_US);
    }

    if (new_dir != COIL_DIR_STOP && duty_pct > 0.0f) {
        uint16_t duty_counts = (uint16_t)((duty_pct / 100.0f) * PCA9685_DUTY_MAX + 0.5f);
        uint8_t ch = (new_dir == COIL_DIR_FORWARD) ? rpwm_ch : lpwm_ch;
        pca9685_set_duty(g->pca9685_addr, ch, duty_counts);
    }
    *cur_dir = new_dir;
}

static void init_defaults(coil_state_t *c, uint8_t id)
{
    memset(c, 0, sizeof(*c));
    c->id = id;
    c->enabled = false;              // safe default: every coil starts OFF, per your software-EN requirement
    c->mode = COIL_MODE_MANUAL;
    c->dir = COIL_DIR_STOP;
    c->i_limit_a = 10.0f;            // conservative placeholder -- raise via COIL_SET_ILIMIT once bench-verified
    c->pi_kp = 80.0f;
    c->pi_ki = 40.0f;
    c->bts_cal_scale = 1.0f;
    c->bts_cal_offset = 0.0f;
    c->fault = COIL_FAULT_NONE;
}

esp_err_t coil_subsystem_init(void)
{
    esp_err_t err = i2c_bus_init();
    if (err != ESP_OK) return err;

    for (uint8_t id = 1; id <= COIL_COUNT; id++) {
        init_defaults(get_mut(id), id);
    }

    // Every group's OE line starts HIGH (PCA9685 OE is active-low --
    // outputs disabled) until that chip is verified initialized, so we
    // never drive a BTS7960 input from an unconfigured PWM register.
    for (coil_group_t g = 0; g < GROUP_COUNT; g++) {
        uint8_t oe = GROUP_CONFIG[g].oe_gpio;
        gpio_reset_pin(oe);
        gpio_set_direction(oe, GPIO_MODE_OUTPUT);
        gpio_set_level(oe, 1);
    }

    // Per-coil INA228 shunt sensors, one group (one bus segment) at a time.
    for (coil_group_t g = 0; g < GROUP_COUNT; g++) {
        const group_config_t *gc = &GROUP_CONFIG[g];
        i2c_bus_select_segment(coil_segment_for_group(g));
        for (uint8_t id = gc->coil_start; id <= gc->coil_end; id++) {
            const coil_config_t *cc = hw_coil_config(id);
            uint8_t addr = hw_ina228_coil_addr(cc->local_index);
            esp_err_t e = ina228_init(&s_coil_ina228[id - 1], addr, COIL_SHUNT_OHMS, COIL_MAX_EXPECTED_AMPS);
            if (e != ESP_OK) {
                ESP_LOGW(TAG, "coil %u: INA228 init failed (addr=0x%02X, seg=group %s): 0x%x", id, addr, gc->name, e);
            }
        }
    }

    // Rail-sense INA228s (3.3V / 5V) -- see hw_config.h, no segmentation needed.
    i2c_bus_select_segment(I2C_SEG_RAIL);
    ina228_init(&s_rail_ina228[0], RAIL_SENSE_3V3_ADDR, RAIL_SHUNT_OHMS, RAIL_MAX_EXPECTED_AMPS);
    ina228_init(&s_rail_ina228[1], RAIL_SENSE_5V_ADDR, RAIL_SHUNT_OHMS, RAIL_MAX_EXPECTED_AMPS);

    // Bring up each PCA9685: default frequency, all channels off, then
    // enable its OE line only after that succeeds.
    i2c_bus_select_segment(I2C_SEG_PWM);
    for (coil_group_t g = 0; g < GROUP_COUNT; g++) {
        const group_config_t *gc = &GROUP_CONFIG[g];
        esp_err_t e = pca9685_init(gc->pca9685_addr);
        if (e == ESP_OK) {
            pca9685_set_freq_hz(gc->pca9685_addr, 1000.0f);   // safe mid-range default, see pca9685.h ceiling notes
            gpio_set_level(gc->oe_gpio, 0);                    // enable outputs
        } else {
            ESP_LOGE(TAG, "group %s: PCA9685 init failed (addr=0x%02X): 0x%x -- OE left disabled", gc->name, gc->pca9685_addr, e);
        }
    }

    ESP_LOGI(TAG, "coil subsystem ready: %d coils across %d groups, all EN=off by default", COIL_COUNT, GROUP_COUNT);
    return ESP_OK;
}

esp_err_t coil_set_enabled(uint8_t id, bool enabled)
{
    coil_state_t *c = get_mut(id);
    if (!c) return ESP_ERR_INVALID_ARG;
    const coil_config_t *cc = hw_coil_config(id);

    c->enabled = enabled;
    if (!enabled) {
        c->wave_running = false;
        c->current_sp_a = 0.0f;
        s_pi_integral[id - 1] = 0.0f;
        i2c_bus_select_segment(I2C_SEG_PWM);
        apply_direction_duty(cc, COIL_DIR_STOP, 0, &c->dir);
        c->duty_pct = 0;
    }
    return ESP_OK;
}

esp_err_t coil_clear_fault(uint8_t id)
{
    coil_state_t *c = get_mut(id);
    if (!c) return ESP_ERR_INVALID_ARG;
    c->fault = COIL_FAULT_NONE;
    return ESP_OK;
}

static bool coil_can_drive(const coil_state_t *c)
{
    return c->enabled && c->fault == COIL_FAULT_NONE;
}

esp_err_t coil_set_mode(uint8_t id, coil_mode_t mode)
{
    coil_state_t *c = get_mut(id);
    if (!c) return ESP_ERR_INVALID_ARG;
    if (!coil_can_drive(c)) return ESP_ERR_INVALID_STATE;

    const coil_config_t *cc = hw_coil_config(id);
    i2c_bus_select_segment(I2C_SEG_PWM);
    apply_direction_duty(cc, COIL_DIR_STOP, 0, &c->dir);   // mode switch always stops drive first -- safe transition
    c->duty_pct = 0;
    c->wave_running = false;
    c->current_sp_a = 0.0f;
    s_pi_integral[id - 1] = 0.0f;
    c->mode = mode;
    return ESP_OK;
}

esp_err_t coil_set_manual(uint8_t id, coil_dir_t dir, float duty_pct)
{
    coil_state_t *c = get_mut(id);
    if (!c) return ESP_ERR_INVALID_ARG;
    if (!coil_can_drive(c)) return ESP_ERR_INVALID_STATE;
    if (c->mode != COIL_MODE_MANUAL) return ESP_ERR_INVALID_STATE;   // caller must COIL_MODE,<id>,MANUAL first

    if (duty_pct < 0.0f) duty_pct = 0.0f;
    if (duty_pct > 100.0f) duty_pct = 100.0f;
    const coil_config_t *cc = hw_coil_config(id);
    i2c_bus_select_segment(I2C_SEG_PWM);
    apply_direction_duty(cc, dir, duty_pct, &c->dir);
    c->duty_pct = (dir == COIL_DIR_STOP) ? 0.0f : duty_pct;
    return ESP_OK;
}

esp_err_t coil_stop(uint8_t id)
{
    coil_state_t *c = get_mut(id);
    if (!c) return ESP_ERR_INVALID_ARG;
    const coil_config_t *cc = hw_coil_config(id);
    c->wave_running = false;
    c->current_sp_a = 0.0f;
    s_pi_integral[id - 1] = 0.0f;
    i2c_bus_select_segment(I2C_SEG_PWM);
    apply_direction_duty(cc, COIL_DIR_STOP, 0, &c->dir);
    c->duty_pct = 0;
    return ESP_OK;
}

esp_err_t coil_set_current_sp(uint8_t id, float amps)
{
    coil_state_t *c = get_mut(id);
    if (!c) return ESP_ERR_INVALID_ARG;
    if (c->mode != COIL_MODE_CLOSEDLOOP) return ESP_ERR_INVALID_STATE;
    c->current_sp_a = amps;
    return ESP_OK;
}

esp_err_t coil_set_pi_gains(uint8_t id, float kp, float ki)
{
    coil_state_t *c = get_mut(id);
    if (!c) return ESP_ERR_INVALID_ARG;
    c->pi_kp = kp;
    c->pi_ki = ki;
    s_pi_integral[id - 1] = 0.0f;
    return ESP_OK;
}

esp_err_t coil_set_ilimit(uint8_t id, float amps)
{
    coil_state_t *c = get_mut(id);
    if (!c) return ESP_ERR_INVALID_ARG;
    if (amps <= 0.0f || amps > COIL_MAX_EXPECTED_AMPS) return ESP_ERR_INVALID_ARG;
    c->i_limit_a = amps;
    return ESP_OK;
}

esp_err_t coil_set_wave(uint8_t id, bool is_tri, float amp_a, float freq_hz, float offset_a)
{
    coil_state_t *c = get_mut(id);
    if (!c) return ESP_ERR_INVALID_ARG;
    if (freq_hz < 0.1f || freq_hz > 100.0f) return ESP_ERR_INVALID_ARG;   // see README "PWM frequency reality"
    c->wave_is_tri = is_tri;
    c->wave_amp_a = amp_a;
    c->wave_freq_hz = freq_hz;
    c->wave_offset_a = offset_a;
    c->mode = is_tri ? COIL_MODE_WAVE_TRI : COIL_MODE_WAVE_SINE;
    return ESP_OK;
}

esp_err_t coil_wave_start(uint8_t id)
{
    coil_state_t *c = get_mut(id);
    if (!c) return ESP_ERR_INVALID_ARG;
    if (c->mode != COIL_MODE_WAVE_SINE && c->mode != COIL_MODE_WAVE_TRI) return ESP_ERR_INVALID_STATE;
    if (!coil_can_drive(c)) return ESP_ERR_INVALID_STATE;
    s_wave_phase[id - 1] = 0.0;
    s_pi_integral[id - 1] = 0.0f;
    c->wave_running = true;
    return ESP_OK;
}

esp_err_t coil_wave_stop(uint8_t id)
{
    coil_state_t *c = get_mut(id);
    if (!c) return ESP_ERR_INVALID_ARG;
    c->wave_running = false;
    c->current_sp_a = 0.0f;
    const coil_config_t *cc = hw_coil_config(id);
    i2c_bus_select_segment(I2C_SEG_PWM);
    apply_direction_duty(cc, COIL_DIR_STOP, 0, &c->dir);
    c->duty_pct = 0;
    return ESP_OK;
}

esp_err_t coil_set_bts_cal(uint8_t id, float scale, float offset)
{
    coil_state_t *c = get_mut(id);
    if (!c) return ESP_ERR_INVALID_ARG;
    c->bts_cal_scale = scale;
    c->bts_cal_offset = offset;
    return ESP_OK;
}

esp_err_t coil_group_set_freq(coil_group_t group, float freq_hz)
{
    if (group >= GROUP_COUNT) return ESP_ERR_INVALID_ARG;
    i2c_bus_select_segment(I2C_SEG_PWM);
    return pca9685_set_freq_hz(GROUP_CONFIG[group].pca9685_addr, freq_hz);
}

esp_err_t coil_group_set_enabled(coil_group_t group, bool enabled)
{
    if (group >= GROUP_COUNT) return ESP_ERR_INVALID_ARG;
    gpio_set_level(GROUP_CONFIG[group].oe_gpio, enabled ? 0 : 1);   // OE is active-low
    return ESP_OK;
}

static void run_wave_step(coil_state_t *c, float dt_s)
{
    if (!c->wave_running || c->wave_freq_hz <= 0.0f) return;
    double *phase = &s_wave_phase[c->id - 1];
    *phase += 2.0 * M_PI * c->wave_freq_hz * (double)dt_s;
    if (*phase > 2.0 * M_PI) *phase -= 2.0 * M_PI;

    float shape;
    if (c->wave_is_tri) {
        double t = *phase / (2.0 * M_PI);
        shape = (float)(4.0 * fabs(t - floor(t + 0.5)) - 1.0);
    } else {
        shape = (float)sin(*phase);
    }
    c->current_sp_a = c->wave_offset_a + c->wave_amp_a * shape;
}

// Assumes I2C_SEG_PWM is already selected.
static void run_pi_step(coil_state_t *c, const coil_config_t *cc, float dt_s)
{
    float error = c->current_sp_a - c->i_shunt_a;   // i_shunt_a = trusted feedback source (see README)

    s_pi_integral[c->id - 1] += error * dt_s;
    if (s_pi_integral[c->id - 1] > PI_INTEGRAL_CLAMP_PCT)  s_pi_integral[c->id - 1] = PI_INTEGRAL_CLAMP_PCT;
    if (s_pi_integral[c->id - 1] < -PI_INTEGRAL_CLAMP_PCT) s_pi_integral[c->id - 1] = -PI_INTEGRAL_CLAMP_PCT;

    float command_pct = c->pi_kp * error + c->pi_ki * s_pi_integral[c->id - 1];
    if (command_pct > 100.0f)  command_pct = 100.0f;
    if (command_pct < -100.0f) command_pct = -100.0f;

    coil_dir_t new_dir = COIL_DIR_STOP;
    float duty_pct = 0.0f;
    if (command_pct > 0.01f)       { new_dir = COIL_DIR_FORWARD; duty_pct = command_pct; }
    else if (command_pct < -0.01f) { new_dir = COIL_DIR_REVERSE; duty_pct = -command_pct; }

    apply_direction_duty(cc, new_dir, duty_pct, &c->dir);
    c->duty_pct = duty_pct;
}

void coil_service_tick(void)
{
    uint32_t t0_ms = (uint32_t)(esp_timer_get_time() / 1000);
    static uint32_t s_last_tick_ms = 0;
    float dt_s = (s_last_tick_ms == 0) ? 0.05f : (t0_ms - s_last_tick_ms) / 1000.0f;
    if (dt_s <= 0.0f) dt_s = 0.001f;
    s_last_tick_ms = t0_ms;

    for (coil_group_t g = 0; g < GROUP_COUNT; g++) {
        const group_config_t *gc = &GROUP_CONFIG[g];

        // 1) Shunt current (trusted source) -- one bus segment for this whole group.
        i2c_bus_select_segment(coil_segment_for_group(g));
        for (uint8_t id = gc->coil_start; id <= gc->coil_end; id++) {
            coil_state_t *c = get_mut(id);
            float amps;
            if (ina228_read_current_a(&s_coil_ina228[id - 1], &amps) == ESP_OK) {
                c->i_shunt_a = amps;
            } else if (c->fault == COIL_FAULT_NONE) {
                c->fault = COIL_FAULT_I2C_SHUNT;
            }
        }

        // 2) BTS-native current (cross-check source).
        i2c_bus_select_segment(I2C_SEG_ADC);
        for (uint8_t id = gc->coil_start; id <= gc->coil_end; id++) {
            coil_state_t *c = get_mut(id);
            const coil_config_t *cc = hw_coil_config(id);
            float volts;
            if (ads7828_read_channel_volts(gc->ads7828_addr, hw_ads7828_channel(cc->local_index), &volts) == ESP_OK) {
                float raw_amps = (volts / ADS7828_VREF_V) * BTS_ADC_FULLSCALE_AMPS;
                c->i_bts_a = raw_amps * c->bts_cal_scale + c->bts_cal_offset;
            } else if (c->fault == COIL_FAULT_NONE) {
                c->fault = COIL_FAULT_I2C_BTS;
            }
        }

        // 3) Overcurrent trip -- judged on i_shunt_a, the precision source.
        for (uint8_t id = gc->coil_start; id <= gc->coil_end; id++) {
            coil_state_t *c = get_mut(id);
            if (c->enabled && c->fault == COIL_FAULT_NONE && fabsf(c->i_shunt_a) > c->i_limit_a) {
                c->fault = COIL_FAULT_OVERCURRENT;
                ESP_LOGE(TAG, "coil %u OVERCURRENT: %.3fA > limit %.3fA", id, c->i_shunt_a, c->i_limit_a);
            }
        }

        // 4) Control step (waveform + PI) and PWM apply.
        i2c_bus_select_segment(I2C_SEG_PWM);
        for (uint8_t id = gc->coil_start; id <= gc->coil_end; id++) {
            coil_state_t *c = get_mut(id);
            const coil_config_t *cc = hw_coil_config(id);

            if (!coil_can_drive(c)) {
                apply_direction_duty(cc, COIL_DIR_STOP, 0, &c->dir);
                c->duty_pct = 0;
                continue;
            }
            if (c->mode == COIL_MODE_WAVE_SINE || c->mode == COIL_MODE_WAVE_TRI) {
                run_wave_step(c, dt_s);
                if (c->wave_running) run_pi_step(c, cc, dt_s);
            } else if (c->mode == COIL_MODE_CLOSEDLOOP) {
                run_pi_step(c, cc, dt_s);
            }
            // MANUAL: duty/direction already applied synchronously by coil_set_manual().
        }
    }

    s_last_cycle_ms = (uint32_t)(esp_timer_get_time() / 1000) - t0_ms;
}
