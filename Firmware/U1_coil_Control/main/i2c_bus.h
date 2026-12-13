#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// ---------------------------------------------------------------------------
// U1 has exactly ONE physical I2C master (PIN_I2C_SCL_MASTER/SDA_MASTER),
// fanned out to SIX mutually-exclusive downstream segments through NTS0102
// buffers (rail-sense / ADS7828 / PCA9685, per the schematic, plus the coil
// current-sense bus split three ways -- see hw_config.h for why). Only ONE
// segment may be enabled at a time: enabling two simultaneously would tie
// two different downstream buses onto the shared master lines through their
// respective buffers and cause bus contention the moment two devices drive
// SDA differently. i2c_bus_select_segment() enforces "at most one" for you.
// ---------------------------------------------------------------------------
typedef enum {
    I2C_SEG_RAIL = 0,     // SCL1/SDA1 -- 2x rail-sense INA228
    I2C_SEG_ADC,          // SCL2/SDA2 -- 3x ADS7828 (BTS7960-native current)
    I2C_SEG_PWM,          // SCL3/SDA3 -- 3x PCA9685
    I2C_SEG_COIL_A,       // SCL/SDA, group A live -- coils 1-8 INA228 (shunt current)
    I2C_SEG_COIL_B,       // SCL/SDA, group B live -- coils 9-16 INA228
    I2C_SEG_COIL_C,       // SCL/SDA, group C live -- coils 17-21 INA228
    I2C_SEG_COUNT,
    I2C_SEG_NONE = I2C_SEG_COUNT,   // all segments disabled (safe idle state)
} i2c_segment_t;

esp_err_t i2c_bus_init(void);

// Enables exactly one segment (disabling all others first) and gives the
// NTS0102 buffer + downstream device a moment to settle before returning.
void i2c_bus_select_segment(i2c_segment_t seg);

// One-shot register write, e.g. { reg, val }. Adds/removes the device handle
// around the transaction so addresses can safely be reused across segments
// (see hw_config.h -- coil INA228 addresses repeat across groups A/B/C).
esp_err_t i2c_bus_write(uint8_t addr, const uint8_t *data, size_t len);

// Write `wlen` bytes (typically a register pointer), then read `rlen` bytes
// back with a repeated start -- the standard "select register, then read"
// pattern used by INA228/ADS7828/PCA9685 register reads.
esp_err_t i2c_bus_write_read(uint8_t addr, const uint8_t *wdata, size_t wlen,
                              uint8_t *rdata, size_t rlen);

// Cheap presence probe (zero-length write) -- used by the SCAN command.
// Returns true if the device ACKed its address.
bool i2c_bus_probe(uint8_t addr);

#ifdef __cplusplus
}
#endif
