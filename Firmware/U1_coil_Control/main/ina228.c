#include "ina228.h"
#include "i2c_bus.h"

#define REG_CONFIG      0x00
#define REG_ADC_CONFIG  0x01
#define REG_SHUNT_CAL   0x02
#define REG_VSHUNT      0x04   // 24-bit, top 20 bits signed, ADCRANGE=0 -> 312.5 nV/LSB
#define REG_VBUS        0x05   // 24-bit, top 20 bits signed (always positive), 195.3125 uV/LSB
#define REG_CURRENT     0x07   // 24-bit, top 20 bits signed, LSB = current_lsb_a

static const float VBUS_LSB_V   = 195.3125e-6f;
static const float VSHUNT_LSB_V = 312.5e-9f;   // ADCRANGE=0 (+-163.84mV)

static esp_err_t write_reg16(uint8_t addr, uint8_t reg, uint16_t val)
{
    uint8_t buf[3] = { reg, (uint8_t)(val >> 8), (uint8_t)(val & 0xFF) };
    return i2c_bus_write(addr, buf, sizeof(buf));
}

// Reads a 24-bit register and returns the top 20 bits, sign-extended to int32.
static esp_err_t read_reg24_signed20(uint8_t addr, uint8_t reg, int32_t *out)
{
    uint8_t raw[3];
    esp_err_t err = i2c_bus_write_read(addr, &reg, 1, raw, sizeof(raw));
    if (err != ESP_OK) return err;

    uint32_t raw24 = ((uint32_t)raw[0] << 16) | ((uint32_t)raw[1] << 8) | raw[2];
    int32_t value20 = (int32_t)(raw24 >> 4);   // top 20 of 24 bits, bottom 4 reserved
    if (value20 & (1 << 19)) {
        value20 -= (1 << 20);   // sign-extend 20-bit two's complement
    }
    *out = value20;
    return ESP_OK;
}

esp_err_t ina228_init(ina228_dev_t *dev, uint8_t addr, float shunt_ohms, float max_expected_amps)
{
    dev->addr = addr;
    dev->shunt_ohms = shunt_ohms;
    dev->current_lsb_a = max_expected_amps / (float)(1 << 19);   // datasheet: Imax / 2^19

    esp_err_t err = write_reg16(addr, REG_CONFIG, 0x0000);   // default: no reset, ADCRANGE=0 (+-163.84mV)
    if (err != ESP_OK) return err;

    err = write_reg16(addr, REG_ADC_CONFIG, 0xFB68);   // continuous shunt+bus+temp, 1052us conversion, 4x avg
    if (err != ESP_OK) return err;

    // SHUNT_CAL = 13107.2e6 * CURRENT_LSB[A] * R_SHUNT[ohm]  (ADCRANGE=0)
    float shunt_cal_f = 13107.2e6f * dev->current_lsb_a * shunt_ohms;
    uint16_t shunt_cal = (uint16_t)(shunt_cal_f + 0.5f);
    return write_reg16(addr, REG_SHUNT_CAL, shunt_cal);
}

esp_err_t ina228_read_current_a(const ina228_dev_t *dev, float *out_amps)
{
    int32_t raw;
    esp_err_t err = read_reg24_signed20(dev->addr, REG_CURRENT, &raw);
    if (err != ESP_OK) return err;
    *out_amps = raw * dev->current_lsb_a;
    return ESP_OK;
}

esp_err_t ina228_read_bus_voltage_v(const ina228_dev_t *dev, float *out_volts)
{
    int32_t raw;
    esp_err_t err = read_reg24_signed20(dev->addr, REG_VBUS, &raw);
    if (err != ESP_OK) return err;
    *out_volts = raw * VBUS_LSB_V;
    return ESP_OK;
}

esp_err_t ina228_read_shunt_voltage_mv(const ina228_dev_t *dev, float *out_mv)
{
    int32_t raw;
    esp_err_t err = read_reg24_signed20(dev->addr, REG_VSHUNT, &raw);
    if (err != ESP_OK) return err;
    *out_mv = raw * VSHUNT_LSB_V * 1000.0f;
    return ESP_OK;
}
