#pragma once
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// Plain register driver for NXP/TI PCA9685 (16-ch, 12-bit PWM, I2C).
// Caller is responsible for calling i2c_bus_select_segment(I2C_SEG_PWM)
// first -- this module never touches segment selection itself, since it
// has no idea it's sharing a fanned-out bus (see i2c_bus.h).
//
// Hardware ceiling (datasheet, internal 25MHz osc): 24 Hz - 1526 Hz, and
// that frequency is shared by ALL 16 channels on one chip -- there is no
// per-channel frequency, only per-channel duty/phase. An external clock
// (EXT_CLK_PWMx, up to 50MHz per datasheet) can raise the ceiling roughly
// proportionally, but nowhere near 10kHz with usable duty resolution, and
// still shared per-chip. See ../README.md "PWM frequency reality" section.

#define PCA9685_FREQ_MIN_HZ   24.0f
#define PCA9685_FREQ_MAX_HZ   1526.0f
#define PCA9685_DUTY_MAX      4095

esp_err_t pca9685_init(uint8_t addr);
esp_err_t pca9685_set_freq_hz(uint8_t addr, float freq_hz);
esp_err_t pca9685_set_duty(uint8_t addr, uint8_t channel, uint16_t duty_12bit);   // 0..4095
esp_err_t pca9685_channel_off(uint8_t addr, uint8_t channel);
esp_err_t pca9685_all_off(uint8_t addr);

#ifdef __cplusplus
}
#endif
