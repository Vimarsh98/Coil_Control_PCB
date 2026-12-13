#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// Plain register driver for TI INA228 (20-bit shunt-current/bus-voltage
// monitor, I2C). Used both for the 21x per-coil shunt current sensors
// (R_CSx = 0.002 ohm, see Coil_interface.kicad_sch) and the 2x rail-sense
// monitors (R_CS1/R_CS21 = 0.04 ohm, see LDO_3.3V.kicad_sch / DCDC_+5V.kicad_sch).
//
// Caller is responsible for selecting the right bus segment first
// (i2c_bus_select_segment) -- this module doesn't know which physical
// segment its address currently lives on.

typedef struct {
    uint8_t addr;
    float   shunt_ohms;
    float   current_lsb_a;   // computed at init from max_expected_amps
} ina228_dev_t;

// max_expected_amps sets the CURRENT register's LSB size (20-bit signed
// range): pick comfortably above the highest current you expect so the
// reading never clips, but not so high you lose resolution.
esp_err_t ina228_init(ina228_dev_t *dev, uint8_t addr, float shunt_ohms, float max_expected_amps);

esp_err_t ina228_read_current_a(const ina228_dev_t *dev, float *out_amps);
esp_err_t ina228_read_bus_voltage_v(const ina228_dev_t *dev, float *out_volts);
esp_err_t ina228_read_shunt_voltage_mv(const ina228_dev_t *dev, float *out_mv);

#ifdef __cplusplus
}
#endif
