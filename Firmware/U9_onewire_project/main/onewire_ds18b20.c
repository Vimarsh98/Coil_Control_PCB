#include <string.h>
#include "onewire_ds18b20.h"
#include "onewire_bus.h"
#include "onewire_device.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_rom_sys.h"   // esp_rom_delay_us
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "onewire";

// DS18B20 ROM/function commands (Maxim DS18B20 datasheet, Table 3/4).
#define CMD_SKIP_ROM        0xCC
#define CMD_MATCH_ROM       0x55
#define CMD_CONVERT_T       0x44
#define CMD_READ_SCRATCHPAD 0xBE
#define CMD_WRITE_SCRATCHPAD 0x4E

#define DS18B20_FAMILY_CODE 0x28

static onewire_bus_handle_t s_bus = NULL;

// ---------------------------------------------------------------------------
// Dallas/Maxim CRC8 (polynomial x^8 + x^5 + x^4 + 1, i.e. 0x8C reflected),
// implemented locally so this file has no dependency on a particular CRC
// helper signature from the onewire_bus component version installed.
// ---------------------------------------------------------------------------
static uint8_t crc8_maxim(const uint8_t *data, size_t len)
{
    uint8_t crc = 0;
    for (size_t i = 0; i < len; i++) {
        uint8_t inbyte = data[i];
        for (int b = 0; b < 8; b++) {
            uint8_t mix = (crc ^ inbyte) & 0x01;
            crc >>= 1;
            if (mix) {
                crc ^= 0x8C;
            }
            inbyte >>= 1;
        }
    }
    return crc;
}

#if ONEWIRE_USE_BUFFERS

static void segment_select(int segment)
{
    // Only one branch enabled at a time -- see header comment on why.
    gpio_set_level(ONEWIRE_BUFF_EN0_GPIO, segment == 0 ? 1 : 0);
    gpio_set_level(ONEWIRE_BUFF_EN1_GPIO, segment == 1 ? 1 : 0);
    esp_rom_delay_us(100); // let the NTS0102 buffer settle before driving the line
}

static void segment_select_none(void)
{
    gpio_set_level(ONEWIRE_BUFF_EN0_GPIO, 0);
    gpio_set_level(ONEWIRE_BUFF_EN1_GPIO, 0);
}

#else

// No NTS0102 buffers populated: single unbuffered bus on ONEWIRE_MASTER_GPIO,
// nothing to gate. Kept as no-ops so the rest of the file doesn't need to
// special-case ONEWIRE_USE_BUFFERS at every call site.
static void segment_select(int segment) { (void)segment; }
static void segment_select_none(void) { }

#endif // ONEWIRE_USE_BUFFERS

static esp_err_t ensure_bus_init(void)
{
    if (s_bus != NULL) {
        return ESP_OK;
    }

#if ONEWIRE_USE_BUFFERS
    gpio_config_t en_cfg = {
        .pin_bit_mask = (1ULL << ONEWIRE_BUFF_EN0_GPIO) | (1ULL << ONEWIRE_BUFF_EN1_GPIO),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&en_cfg));
    segment_select_none();
#endif

    onewire_bus_config_t bus_config = {
        .bus_gpio_num = ONEWIRE_MASTER_GPIO,
    };
    onewire_bus_rmt_config_t rmt_config = {
        .max_rx_bytes = 10, // longest single transaction we issue is a 9-byte scratchpad read
    };
    esp_err_t err = onewire_new_bus_rmt(&bus_config, &rmt_config, &s_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "onewire_new_bus_rmt failed: 0x%x -- check ONEWIRE_MASTER_GPIO", err);
    }
    return err;
}

// A hard bus error (anything other than ESP_OK, meaning a device answered, or
// ESP_ERR_NOT_FOUND, meaning the bus is healthy but nothing answered) means the
// RMT peripheral itself glitched -- e.g. its receive channel got left in a
// not-enabled state -- and every future transaction on this same handle would
// keep failing identically. There's no in-place recovery for that, so tear the
// handle down and let the next call's ensure_bus_init() build a fresh one.
// This is the software equivalent of resetting the bus; previously the only
// way to recover from this state was a full ESP32 power cycle.
static void invalidate_bus_on_error(esp_err_t err)
{
    if (err != ESP_OK && err != ESP_ERR_NOT_FOUND && s_bus != NULL) {
        ESP_LOGW(TAG, "1-Wire bus error (0x%x) -- reinitializing bus before next scan/read", err);
        onewire_bus_del(s_bus);
        s_bus = NULL;
    }
}

uint32_t onewire_conversion_time_ms(temp_accuracy_t accuracy)
{
    // DS18B20 datasheet Table 2 (max conversion time), rounded up slightly for margin.
    switch (accuracy) {
        case ACCURACY_LOW_9BIT:   return 100;
        case ACCURACY_MED_10BIT: return 200;
        case ACCURACY_HIGH_11BIT: return 400;
        case ACCURACY_MAX_12BIT:
        default:                  return 800;
    }
}

uint32_t onewire_min_interval_ms(int sensor_count, temp_accuracy_t accuracy)
{
    // Conversion happens once per segment (broadcast Skip-ROM), so it is paid
    // ONEWIRE_NUM_SEGMENTS times (segments are read out sequentially, not
    // concurrently, since they share one physical GPIO through the buffers).
    uint32_t conv_total = onewire_conversion_time_ms(accuracy) * ONEWIRE_NUM_SEGMENTS;

    // Empirically, a Match-ROM (1 reset + 9 cmd/addr bytes) + Read-Scratchpad
    // (1 cmd byte + 9 data bytes) exchange at standard 1-Wire timing takes
    // roughly 8-12 ms including the two bus resets. We budget 12 ms/sensor.
    const uint32_t per_sensor_read_ms = 12;
    uint32_t read_total = (uint32_t)sensor_count * per_sensor_read_ms;

    const uint32_t safety_margin_ms = 100;

    return conv_total + read_total + safety_margin_ms;
}

const char *onewire_fault_str(sensor_fault_t f)
{
    switch (f) {
        case SENSOR_FAULT_NONE:               return "OK";
        case SENSOR_FAULT_CRC:                return "CRC_ERROR";
        case SENSOR_FAULT_BUS:                return "BUS_ERROR";
        case SENSOR_FAULT_READ_TIMEOUT:       return "READ_TIMEOUT";
        case SENSOR_FAULT_POWER_ON_DEFAULT:   return "POWER_ON_DEFAULT_85C";
        case SENSOR_FAULT_OUT_OF_RANGE:       return "OUT_OF_RANGE";
        default:                              return "UNKNOWN";
    }
}

int onewire_scan_all_segments(sensor_reading_t *out_sensors, int max_sensors)
{
    if (ensure_bus_init() != ESP_OK) {
        return 0;
    }

    int total_found = 0;

    for (int seg = 0; seg < ONEWIRE_NUM_SEGMENTS && total_found < max_sensors; seg++) {
        // A previous segment (or a stale handle from before this SCAN) may have
        // been invalidated by a hard error below -- rebuild it so this segment
        // still gets a clean attempt instead of failing for the rest of the scan.
        if (ensure_bus_init() != ESP_OK) {
            ESP_LOGE(TAG, "Segment %d: bus unavailable, skipping", seg);
            continue;
        }
        segment_select(seg);

        onewire_device_iter_handle_t iter = NULL;
        if (onewire_new_device_iter(s_bus, &iter) != ESP_OK) {
#if ONEWIRE_USE_BUFFERS
            ESP_LOGE(TAG, "Segment %d: failed to start device search (no presence pulse? check wiring/EN pin)", seg);
#else
            ESP_LOGE(TAG, "Segment %d: failed to start device search (no presence pulse? check wiring/pull-up on GPIO%d)",
                     seg, ONEWIRE_MASTER_GPIO);
#endif
            continue;
        }

        onewire_device_t next_device;
        esp_err_t search_result;
        int found_this_segment = 0;
        while (true) {
            search_result = onewire_device_iter_get_next(iter, &next_device);
            if (search_result == ESP_ERR_NOT_FOUND) {
                break; // normal end of search for this segment (bus healthy, nothing left)
            }
            if (search_result != ESP_OK) {
                // Hard bus/RMT error -- stop retrying this segment (the old code
                // looped here forever on anything other than ESP_ERR_NOT_FOUND,
                // hanging whichever task called SCAN until the board was
                // power-cycled) and reinit the bus so later segments/cycles
                // start clean instead of repeating the same failure forever.
                ESP_LOGE(TAG, "Segment %d: device search aborted (err 0x%x)", seg, search_result);
                invalidate_bus_on_error(search_result);
                break;
            }
            uint8_t family = (uint8_t)(next_device.address & 0xFF);
            if (family != DS18B20_FAMILY_CODE) {
                ESP_LOGW(TAG, "Segment %d: found non-DS18B20 device family 0x%02X (ROM 0x%016llX) - skipping",
                         seg, family, (unsigned long long)next_device.address);
                continue;
            }
            if (total_found >= max_sensors) {
                ESP_LOGW(TAG, "CFG_MAX_SENSORS reached - increase it if you have >%d sensors", max_sensors);
                break;
            }
            sensor_reading_t *s = &out_sensors[total_found];
            memset(s, 0, sizeof(*s));
            s->rom_code = next_device.address;
            s->bus_segment = (uint8_t)seg;
            s->present = true;
            s->fault = SENSOR_FAULT_NONE;
            total_found++;
            found_this_segment++;
        }

        onewire_del_device_iter(iter);
        ESP_LOGI(TAG, "Segment %d: found %d DS18B20 sensor(s)", seg, found_this_segment);
    }

    segment_select_none();

#if ONEWIRE_USE_BUFFERS
    if (total_found != 38) {
        ESP_LOGW(TAG, "Discovered %d sensors, expected 38 -- check wiring / connectors if this is unexpected", total_found);
    } else {
        ESP_LOGI(TAG, "All 38 sensors discovered successfully");
    }
#else
    ESP_LOGI(TAG, "Discovered %d sensor(s) on GPIO%d", total_found, ONEWIRE_MASTER_GPIO);
#endif
    return total_found;
}

static uint8_t resolution_config_byte(temp_accuracy_t accuracy)
{
    // Scratchpad byte 4 (CONFIG): bit7=1(fixed), bits6:5=R1:R0, bits4:0=1(fixed).
    switch (accuracy) {
        case ACCURACY_LOW_9BIT:   return 0x1F;
        case ACCURACY_MED_10BIT: return 0x3F;
        case ACCURACY_HIGH_11BIT: return 0x5F;
        case ACCURACY_MAX_12BIT:
        default:                  return 0x7F;
    }
}

static esp_err_t match_rom(uint64_t rom_code)
{
    uint8_t buf[9];
    buf[0] = CMD_MATCH_ROM;
    memcpy(&buf[1], &rom_code, 8); // ROM is transmitted LSB-first, matches little-endian layout
    return onewire_bus_write_bytes(s_bus, buf, sizeof(buf));
}

esp_err_t onewire_set_resolution_all(const sensor_reading_t *sensors, int count, temp_accuracy_t accuracy)
{
    if (ensure_bus_init() != ESP_OK) {
        return ESP_FAIL;
    }
    uint8_t cfg_byte = resolution_config_byte(accuracy);
    esp_err_t last_err = ESP_OK;

    for (int i = 0; i < count; i++) {
        if (ensure_bus_init() != ESP_OK) { // rebuild if a prior iteration invalidated the bus
            last_err = ESP_FAIL;
            continue;
        }
        segment_select(sensors[i].bus_segment);
        esp_err_t reset_err = onewire_bus_reset(s_bus);
        if (reset_err != ESP_OK) {
            ESP_LOGW(TAG, "Reset failed while setting resolution for ROM 0x%016llX",
                     (unsigned long long)sensors[i].rom_code);
            invalidate_bus_on_error(reset_err);
            last_err = ESP_FAIL;
            continue;
        }
        if (match_rom(sensors[i].rom_code) != ESP_OK) {
            last_err = ESP_FAIL;
            continue;
        }
        uint8_t write_cmd[4] = { CMD_WRITE_SCRATCHPAD, 0x00, 0x00, cfg_byte }; // TH=0, TL=0 (alarms unused)
        if (onewire_bus_write_bytes(s_bus, write_cmd, sizeof(write_cmd)) != ESP_OK) {
            last_err = ESP_FAIL;
        }
    }
    segment_select_none();
    ESP_LOGI(TAG, "Resolution set to %d-bit on %d sensor(s)", accuracy, count);
    return last_err;
}

esp_err_t onewire_read_all_sensors(sensor_reading_t *sensors, int count, temp_accuracy_t accuracy)
{
    if (ensure_bus_init() != ESP_OK) {
        return ESP_FAIL;
    }

    uint32_t conv_wait_ms = onewire_conversion_time_ms(accuracy);

    // --- Phase 1: broadcast "Convert T" once per segment, then wait -------
    for (int seg = 0; seg < ONEWIRE_NUM_SEGMENTS; seg++) {
        // Skip segments with no discovered sensors -- no point powering them up.
        bool any_on_segment = false;
        for (int i = 0; i < count; i++) {
            if (sensors[i].bus_segment == seg) { any_on_segment = true; break; }
        }
        if (!any_on_segment) continue;

        if (ensure_bus_init() != ESP_OK) { // rebuild if a prior segment/cycle invalidated the bus
            for (int i = 0; i < count; i++) {
                if (sensors[i].bus_segment == seg) {
                    sensors[i].fault = SENSOR_FAULT_BUS;
                    sensors[i].fault_count++;
                }
            }
            continue;
        }
        segment_select(seg);
        esp_err_t reset_err = onewire_bus_reset(s_bus);
        if (reset_err != ESP_OK) {
            ESP_LOGE(TAG, "Segment %d: bus reset failed before Convert T -- marking all its sensors BUS_ERROR", seg);
            invalidate_bus_on_error(reset_err);
            for (int i = 0; i < count; i++) {
                if (sensors[i].bus_segment == seg) {
                    sensors[i].fault = SENSOR_FAULT_BUS;
                    sensors[i].fault_count++;
                }
            }
            continue;
        }
        uint8_t cmd[2] = { CMD_SKIP_ROM, CMD_CONVERT_T };
        onewire_bus_write_bytes(s_bus, cmd, sizeof(cmd));
    }
    segment_select_none();
    vTaskDelay(pdMS_TO_TICKS(conv_wait_ms));

    // --- Phase 2: Match-ROM + Read-Scratchpad each sensor individually ----
    for (int i = 0; i < count; i++) {
        sensor_reading_t *s = &sensors[i];

        // This sensor's own reset/read failure only ever touches `s` -- it never
        // marks any other sensor in `sensors[]` faulty, so one bad DS18B20 (or
        // one loose connection) shows up as an error on just that row, not as a
        // dead bus for everyone else on the same segment.
        if (ensure_bus_init() != ESP_OK) { // rebuild if a prior sensor invalidated the bus
            s->fault = SENSOR_FAULT_BUS;
            s->fault_count++;
            continue;
        }
        segment_select(s->bus_segment);

        esp_err_t reset_err = onewire_bus_reset(s_bus);
        if (reset_err != ESP_OK) {
            s->fault = SENSOR_FAULT_BUS;
            s->fault_count++;
            ESP_LOGE(TAG, "ROM 0x%016llX: bus reset failed", (unsigned long long)s->rom_code);
            invalidate_bus_on_error(reset_err);
            continue;
        }
        if (match_rom(s->rom_code) != ESP_OK) {
            s->fault = SENSOR_FAULT_READ_TIMEOUT;
            s->fault_count++;
            continue;
        }
        uint8_t read_cmd = CMD_READ_SCRATCHPAD;
        if (onewire_bus_write_bytes(s_bus, &read_cmd, 1) != ESP_OK) {
            s->fault = SENSOR_FAULT_READ_TIMEOUT;
            s->fault_count++;
            continue;
        }
        uint8_t scratchpad[9] = {0};
        if (onewire_bus_read_bytes(s_bus, scratchpad, sizeof(scratchpad)) != ESP_OK) {
            s->fault = SENSOR_FAULT_READ_TIMEOUT;
            s->fault_count++;
            continue;
        }

        uint8_t crc_calc = crc8_maxim(scratchpad, 8);
        if (crc_calc != scratchpad[8]) {
            s->fault = SENSOR_FAULT_CRC;
            s->fault_count++;
            ESP_LOGE(TAG, "ROM 0x%016llX: CRC mismatch (calc 0x%02X, got 0x%02X)",
                     (unsigned long long)s->rom_code, crc_calc, scratchpad[8]);
            continue;
        }

        int16_t raw = (int16_t)((scratchpad[1] << 8) | scratchpad[0]);
        float temp_c = raw / 16.0f;

        if (raw == 0x0550) { // exact DS18B20 power-on-reset default (85.0000 C)
            s->fault = SENSOR_FAULT_POWER_ON_DEFAULT;
            s->fault_count++;
            s->temperature_c = temp_c;
            ESP_LOGW(TAG, "ROM 0x%016llX: read power-on-reset default value (85.0 C) - conversion may not have run",
                     (unsigned long long)s->rom_code);
            continue;
        }
        if (temp_c < -55.0f || temp_c > 125.0f) {
            s->fault = SENSOR_FAULT_OUT_OF_RANGE;
            s->fault_count++;
            s->temperature_c = temp_c;
            ESP_LOGE(TAG, "ROM 0x%016llX: reading %.4f C outside DS18B20 physical range",
                     (unsigned long long)s->rom_code, temp_c);
            continue;
        }

        s->fault = SENSOR_FAULT_NONE;
        s->temperature_c = temp_c;
    }
    segment_select_none();

    return ESP_OK;
}
