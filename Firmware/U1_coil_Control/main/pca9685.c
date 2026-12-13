#include "pca9685.h"
#include "i2c_bus.h"
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define REG_MODE1        0x00
#define REG_MODE2        0x01
#define REG_LED0_ON_L    0x06
#define REG_ALL_LED_ON_L 0xFA
#define REG_PRESCALE     0xFE

#define MODE1_RESTART  0x80
#define MODE1_SLEEP    0x10
#define MODE1_AI       0x20   // register auto-increment
#define MODE2_OUTDRV   0x04   // totem-pole output (matches BTS7960 PWM input expectations)

static esp_err_t write_reg(uint8_t addr, uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_bus_write(addr, buf, sizeof(buf));
}

static esp_err_t read_reg(uint8_t addr, uint8_t reg, uint8_t *val)
{
    return i2c_bus_write_read(addr, &reg, 1, val, 1);
}

esp_err_t pca9685_init(uint8_t addr)
{
    esp_err_t err = write_reg(addr, REG_MODE2, MODE2_OUTDRV);
    if (err != ESP_OK) return err;
    err = write_reg(addr, REG_MODE1, MODE1_AI);
    if (err != ESP_OK) return err;
    vTaskDelay(pdMS_TO_TICKS(1));   // oscillator wake-up (datasheet: 500us min)
    return pca9685_all_off(addr);
}

esp_err_t pca9685_set_freq_hz(uint8_t addr, float freq_hz)
{
    if (freq_hz < PCA9685_FREQ_MIN_HZ) freq_hz = PCA9685_FREQ_MIN_HZ;
    if (freq_hz > PCA9685_FREQ_MAX_HZ) freq_hz = PCA9685_FREQ_MAX_HZ;

    // prescale = round(osc_clock / (4096 * freq)) - 1, internal osc = 25MHz
    float prescale_f = (25000000.0f / (4096.0f * freq_hz)) - 1.0f;
    uint8_t prescale = (uint8_t)(prescale_f + 0.5f);

    uint8_t mode1_orig;
    esp_err_t err = read_reg(addr, REG_MODE1, &mode1_orig);
    if (err != ESP_OK) return err;

    // Prescale can only be changed while the chip is asleep.
    err = write_reg(addr, REG_MODE1, (uint8_t)((mode1_orig & ~MODE1_RESTART) | MODE1_SLEEP));
    if (err != ESP_OK) return err;
    err = write_reg(addr, REG_PRESCALE, prescale);
    if (err != ESP_OK) return err;
    err = write_reg(addr, REG_MODE1, (uint8_t)(mode1_orig & ~MODE1_SLEEP));
    if (err != ESP_OK) return err;
    vTaskDelay(pdMS_TO_TICKS(1));
    return write_reg(addr, REG_MODE1, (uint8_t)(mode1_orig | MODE1_RESTART));
}

esp_err_t pca9685_set_duty(uint8_t addr, uint8_t channel, uint16_t duty_12bit)
{
    if (channel > 15) return ESP_ERR_INVALID_ARG;
    if (duty_12bit > PCA9685_DUTY_MAX) duty_12bit = PCA9685_DUTY_MAX;

    uint8_t reg = REG_LED0_ON_L + (uint8_t)(4 * channel);
    if (duty_12bit == 0) {
        // Full off: ON=0, OFF full-off bit (bit 4 of OFF_H) set.
        uint8_t buf[5] = { reg, 0x00, 0x00, 0x00, 0x10 };
        return i2c_bus_write(addr, buf, sizeof(buf));
    }
    uint8_t buf[5] = {
        reg,
        0x00, 0x00,                                   // ON = 0 (all channels start their pulse together)
        (uint8_t)(duty_12bit & 0xFF), (uint8_t)((duty_12bit >> 8) & 0x0F),
    };
    return i2c_bus_write(addr, buf, sizeof(buf));
}

esp_err_t pca9685_channel_off(uint8_t addr, uint8_t channel)
{
    return pca9685_set_duty(addr, channel, 0);
}

esp_err_t pca9685_all_off(uint8_t addr)
{
    uint8_t buf[5] = { REG_ALL_LED_ON_L, 0x00, 0x00, 0x00, 0x10 };
    return i2c_bus_write(addr, buf, sizeof(buf));
}
