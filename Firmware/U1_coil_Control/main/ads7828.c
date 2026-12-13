#include "ads7828.h"
#include "i2c_bus.h"

// Single-ended channel select bits are NOT sequential -- ADS7828 interleaves
// them (datasheet "Multiplexer Address" table). Index = channel 0..7.
static const uint8_t CHAN_TO_SEL_BITS[8] = {
    0b000, 0b100, 0b001, 0b101, 0b010, 0b110, 0b011, 0b111,
};

esp_err_t ads7828_read_channel_raw(uint8_t addr, uint8_t channel, uint16_t *out_counts_12bit)
{
    if (channel > 7) return ESP_ERR_INVALID_ARG;

    // Command byte: [SD=1, C2,C1,C0, PD1=0 (ext ref, internal ref unused),
    // PD0=1 (converter on), X, X]
    uint8_t sel = CHAN_TO_SEL_BITS[channel];
    uint8_t cmd = (uint8_t)(0x80 | (sel << 4) | 0x04);

    uint8_t raw[2];
    esp_err_t err = i2c_bus_write_read(addr, &cmd, 1, raw, sizeof(raw));
    if (err != ESP_OK) return err;

    uint16_t raw16 = ((uint16_t)raw[0] << 8) | raw[1];
    *out_counts_12bit = (uint16_t)(raw16 >> 4);   // 12-bit result left-justified in the 16-bit read
    return ESP_OK;
}

esp_err_t ads7828_read_channel_volts(uint8_t addr, uint8_t channel, float *out_volts)
{
    uint16_t counts;
    esp_err_t err = ads7828_read_channel_raw(addr, channel, &counts);
    if (err != ESP_OK) return err;
    *out_volts = (counts / 4095.0f) * ADS7828_VREF_V;
    return ESP_OK;
}
