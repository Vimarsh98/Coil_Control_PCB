#include "i2c_bus.h"
#include "hw_config.h"
#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

static const char *TAG = "i2c_bus";

#define I2C_MASTER_PORT     I2C_NUM_0
#define I2C_MASTER_HZ       100000   // conservative -- shared bus fans out through several NTS0102 buffers
#define SEGMENT_SETTLE_US   200      // NTS0102 propagation + bus capacitance settle after switching segment

static i2c_master_bus_handle_t s_bus = NULL;
static i2c_segment_t s_active_segment = I2C_SEG_NONE;

static uint8_t segment_enable_gpio(i2c_segment_t seg)
{
    switch (seg) {
        case I2C_SEG_RAIL:   return PIN_RAIL_BUS_EN;
        case I2C_SEG_ADC:    return PIN_ADC_BUS_EN;
        case I2C_SEG_PWM:    return PIN_PWM_BUS_EN;
        case I2C_SEG_COIL_A: return GROUP_CONFIG[GROUP_A].i2c_seg_en_gpio;
        case I2C_SEG_COIL_B: return GROUP_CONFIG[GROUP_B].i2c_seg_en_gpio;
        case I2C_SEG_COIL_C: return GROUP_CONFIG[GROUP_C].i2c_seg_en_gpio;
        default:             return 0xFF;
    }
}

esp_err_t i2c_bus_init(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_MASTER_PORT,
        .sda_io_num = PIN_I2C_SDA_MASTER,
        .scl_io_num = PIN_I2C_SCL_MASTER,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    esp_err_t err = i2c_new_master_bus(&bus_cfg, &s_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2c_new_master_bus failed: 0x%x", err);
        return err;
    }

    // All six segment-enable lines: outputs, driven low (every segment
    // disabled) until something explicitly selects one.
    for (i2c_segment_t seg = 0; seg < I2C_SEG_COUNT; seg++) {
        uint8_t gpio = segment_enable_gpio(seg);
        gpio_reset_pin(gpio);
        gpio_set_direction(gpio, GPIO_MODE_OUTPUT);
        gpio_set_level(gpio, 0);
    }
    s_active_segment = I2C_SEG_NONE;
    ESP_LOGI(TAG, "I2C master bus ready on SCL=%d SDA=%d, 6 segments idle", PIN_I2C_SCL_MASTER, PIN_I2C_SDA_MASTER);
    return ESP_OK;
}

void i2c_bus_select_segment(i2c_segment_t seg)
{
    if (seg == s_active_segment) {
        return;
    }
    // Drop every enable line first -- guarantees at most one is ever high,
    // even transiently, which is the whole point (see i2c_bus.h header).
    for (i2c_segment_t s = 0; s < I2C_SEG_COUNT; s++) {
        gpio_set_level(segment_enable_gpio(s), 0);
    }
    if (seg != I2C_SEG_NONE) {
        gpio_set_level(segment_enable_gpio(seg), 1);
    }
    s_active_segment = seg;
    esp_rom_delay_us(SEGMENT_SETTLE_US);
}

static esp_err_t with_device(uint8_t addr, esp_err_t (*fn)(i2c_master_dev_handle_t, void *), void *ctx)
{
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = I2C_MASTER_HZ,
    };
    i2c_master_dev_handle_t dev;
    esp_err_t err = i2c_master_bus_add_device(s_bus, &dev_cfg, &dev);
    if (err != ESP_OK) {
        return err;
    }
    err = fn(dev, ctx);
    i2c_master_bus_rm_device(dev);
    return err;
}

typedef struct { const uint8_t *data; size_t len; } write_ctx_t;
static esp_err_t do_write(i2c_master_dev_handle_t dev, void *ctx)
{
    write_ctx_t *c = (write_ctx_t *)ctx;
    return i2c_master_transmit(dev, c->data, c->len, -1);
}

esp_err_t i2c_bus_write(uint8_t addr, const uint8_t *data, size_t len)
{
    write_ctx_t ctx = { data, len };
    return with_device(addr, do_write, &ctx);
}

typedef struct { const uint8_t *wdata; size_t wlen; uint8_t *rdata; size_t rlen; } wr_ctx_t;
static esp_err_t do_write_read(i2c_master_dev_handle_t dev, void *ctx)
{
    wr_ctx_t *c = (wr_ctx_t *)ctx;
    return i2c_master_transmit_receive(dev, c->wdata, c->wlen, c->rdata, c->rlen, -1);
}

esp_err_t i2c_bus_write_read(uint8_t addr, const uint8_t *wdata, size_t wlen, uint8_t *rdata, size_t rlen)
{
    wr_ctx_t ctx = { wdata, wlen, rdata, rlen };
    return with_device(addr, do_write_read, &ctx);
}

bool i2c_bus_probe(uint8_t addr)
{
    return i2c_master_probe(s_bus, addr, 50) == ESP_OK;
}
