#pragma once
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// Plain driver for TI ADS7828 (8-ch, 12-bit ADC, I2C) -- one per group,
// reading each coil's BTS7960-native IS-pin current sense (see
// Current_Sense_ADC_OUT.kicad_sch). Single-ended mode, external ADC_REF.
//
// Caller selects the bus segment (I2C_SEG_ADC) first, same convention as
// the other drivers in this project.

#define ADS7828_VREF_V   3.3f   // ADC_REF net -- CONFIRM against the actual reference source on this board

esp_err_t ads7828_read_channel_raw(uint8_t addr, uint8_t channel, uint16_t *out_counts_12bit);
esp_err_t ads7828_read_channel_volts(uint8_t addr, uint8_t channel, float *out_volts);

#ifdef __cplusplus
}
#endif
