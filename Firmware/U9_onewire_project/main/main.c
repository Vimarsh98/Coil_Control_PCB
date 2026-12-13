#include <stdio.h>
#include <string.h>
#include <strings.h>   // strcasecmp
#include <stdlib.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "driver/gpio.h"

#include "config_store.h"
#include "time_sync.h"
#include "uart_console.h"
#include "onewire_ds18b20.h"

static const char *TAG = "main";

static device_config_t   s_cfg;
static sensor_reading_t  s_sensors[CFG_MAX_SENSORS];
static int                s_sensor_count = 0;
static char               s_chip_id_hex[13] = "000000000000"; // base MAC, 6 bytes as hex

// Serializes every 1-Wire bus transaction + s_sensors/s_sensor_count access.
// Without it, SCAN / SET_RES (command task) ran concurrently with
// telemetry_task's read cycle on the same bus, corrupting the ROM search --
// SCAN returned a different, too-small count each time (e.g. 2, 8, 19).
static SemaphoreHandle_t  s_bus_lock;
#define BUS_LOCK()   xSemaphoreTake(s_bus_lock, portMAX_DELAY)
#define BUS_UNLOCK() xSemaphoreGive(s_bus_lock)

// ---------------------------------------------------------------------------
// Status LED - purely a visual indicator layered on top of the existing
// fault reporting (sensor_fault_t / the "T,...", "C,..." UART lines below);
// it does not change or replace any of that, it just mirrors it on a GPIO.
//
//   ON  = at least one sensor present AND the most recent read cycle had
//         zero faults across all sensors.
//   OFF = bus empty (no sensors found) OR at least one sensor faulted on
//         the most recent read cycle (CRC/bus/timeout/out-of-range/etc.).
// ---------------------------------------------------------------------------
#define STATUS_LED_GPIO         2     // onboard blue LED on most ESP32 DevKit V1 boards - separate from the 1-Wire bus (GPIO22)
#define STATUS_LED_ACTIVE_HIGH  true  // set to false if your LED sinks to 3V3 instead

static void set_status_led(bool ok)
{
    gpio_set_level(STATUS_LED_GPIO, (ok == STATUS_LED_ACTIVE_HIGH) ? 1 : 0);
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

static void recompute_min_interval(void)
{
    s_cfg.min_interval_ms_cached = onewire_min_interval_ms(s_sensor_count, s_cfg.accuracy);
    if (s_cfg.telemetry_interval_ms < s_cfg.min_interval_ms_cached) {
        if (s_cfg.telemetry_interval_ms == 0) {
            ESP_LOGI(TAG, "No telemetry interval configured - running at the hardware floor of %lu ms for %d sensors @ %d-bit",
                     (unsigned long)s_cfg.min_interval_ms_cached, s_sensor_count, s_cfg.accuracy);
        } else {
            ESP_LOGW(TAG, "Requested interval %lu ms is below the hardware floor of %lu ms for %d sensors @ %d-bit - clamping",
                     (unsigned long)s_cfg.telemetry_interval_ms,
                     (unsigned long)s_cfg.min_interval_ms_cached, s_sensor_count, s_cfg.accuracy);
        }
        s_cfg.telemetry_interval_ms = s_cfg.min_interval_ms_cached;
    }
}

static void do_scan(void)
{
    BUS_LOCK();
    s_sensor_count = onewire_scan_all_segments(s_sensors, CFG_MAX_SENSORS);
    onewire_set_resolution_all(s_sensors, s_sensor_count, s_cfg.accuracy);
    BUS_UNLOCK();
    recompute_min_interval();
    set_status_led(s_sensor_count > 0); // immediate presence feedback; telemetry_task refines this with fault state

    char line[128];
    snprintf(line, sizeof(line), "EVT,SCAN_COMPLETE,found=%d,min_interval_ms=%lu",
             s_sensor_count, (unsigned long)s_cfg.min_interval_ms_cached);
    uart_console_send_line(line);
}

static void send_status(void)
{
    char line[256];
    snprintf(line, sizeof(line),
             "STATUS,chip_id=%s,sensors=%d,accuracy_bits=%d,interval_ms=%lu,min_interval_ms=%lu,time_synced=%d,labels=%u,groups=%u",
             s_chip_id_hex, s_sensor_count, s_cfg.accuracy, (unsigned long)s_cfg.telemetry_interval_ms,
             (unsigned long)s_cfg.min_interval_ms_cached, time_sync_is_synced() ? 1 : 0,
             s_cfg.id_map_count, s_cfg.group_map_count);
    uart_console_send_line(line);
}

static void send_id_list(void)
{
    for (int i = 0; i < s_cfg.id_map_count; i++) {
        char line[96];
        snprintf(line, sizeof(line), "IDMAP,%016" PRIX64 ",%s",
                 s_cfg.id_map[i].rom_code, s_cfg.id_map[i].label);
        uart_console_send_line(line);
    }
}

static void send_group_list(void)
{
    for (int i = 0; i < s_cfg.group_map_count; i++) {
        char line[96];
        snprintf(line, sizeof(line), "GROUPMAP,%016" PRIX64 ",%s",
                 s_cfg.group_map[i].rom_code, s_cfg.group_map[i].group);
        uart_console_send_line(line);
    }
}

// ---------------------------------------------------------------------------
// Command handling
// ---------------------------------------------------------------------------

static void print_help(void)
{
    static const char *lines[] = {
        "HELP,Commands:",
        "HELP,  SET_RES <9|10|11|12>          - set DS18B20 accuracy (bits)",
        "HELP,  SET_INTERVAL <ms>             - set telemetry period (clamped to hardware floor)",
        "HELP,  GET_MININT                    - report computed minimum interval",
        "HELP,  SET_ID <rom_hex16> <label>    - assign a friendly name to a sensor ROM code",
        "HELP,  LIST_ID                       - list all assigned IDs",
        "HELP,  SET_GROUP <rom_hex16> <group> - assign a sensor ROM code to a group",
        "HELP,  LIST_GROUP                    - list all assigned groups",
        "HELP,  SYNC <epoch_ms>               - synchronize wall-clock time from host",
        "HELP,  GET_STATUS                    - report current configuration",
        "HELP,  SCAN                          - re-run 1-Wire bus discovery",
        "HELP,  SAVE                          - persist current config to flash (NVS)",
        "HELP,  HELP                          - show this message",
    };
    for (size_t i = 0; i < sizeof(lines) / sizeof(lines[0]); i++) {
        uart_console_send_line(lines[i]);
    }
}

static void handle_command(const char *line)
{
    char cmd[32] = {0};
    const char *rest = line;
    int consumed = 0;
    if (sscanf(line, "%31s%n", cmd, &consumed) != 1) {
        return;
    }
    rest = line + consumed;
    while (*rest == ' ') rest++;

    if (strcasecmp(cmd, "SET_RES") == 0) {
        int bits = atoi(rest);
        if (bits != 9 && bits != 10 && bits != 11 && bits != 12) {
            uart_console_send_line("ERR,SET_RES expects 9, 10, 11 or 12");
            return;
        }
        s_cfg.accuracy = (temp_accuracy_t)bits;
        BUS_LOCK();
        onewire_set_resolution_all(s_sensors, s_sensor_count, s_cfg.accuracy);
        BUS_UNLOCK();
        recompute_min_interval();
        send_status();

    } else if (strcasecmp(cmd, "SET_INTERVAL") == 0) {
        long ms = atol(rest);
        if (ms <= 0) {
            uart_console_send_line("ERR,SET_INTERVAL expects a positive number of milliseconds");
            return;
        }
        s_cfg.telemetry_interval_ms = (uint32_t)ms;
        recompute_min_interval(); // will clamp + warn if too low, and report the effective value
        send_status();

    } else if (strcasecmp(cmd, "GET_MININT") == 0) {
        char l[96];
        snprintf(l, sizeof(l), "MININT,%lu", (unsigned long)s_cfg.min_interval_ms_cached);
        uart_console_send_line(l);

    } else if (strcasecmp(cmd, "SET_ID") == 0) {
        char rom_hex[32] = {0}, label[CFG_LABEL_MAX_LEN] = {0};
        if (sscanf(rest, "%31s %15s", rom_hex, label) != 2) {
            uart_console_send_line("ERR,usage: SET_ID <rom_hex16> <label>");
            return;
        }
        uint64_t rom = strtoull(rom_hex, NULL, 16);
        if (config_store_set_id(&s_cfg, rom, label) == ESP_OK) {
            char l[64];
            snprintf(l, sizeof(l), "OK,SET_ID,%016" PRIX64 ",%s", rom, label);
            uart_console_send_line(l);
        } else {
            uart_console_send_line("ERR,ID map is full (CFG_MAX_SENSORS)");
        }

    } else if (strcasecmp(cmd, "LIST_ID") == 0) {
        send_id_list();

    } else if (strcasecmp(cmd, "SET_GROUP") == 0) {
        char rom_hex[32] = {0}, group[CFG_GROUP_MAX_LEN] = {0};
        if (sscanf(rest, "%31s %15s", rom_hex, group) != 2) {
            uart_console_send_line("ERR,usage: SET_GROUP <rom_hex16> <group>");
            return;
        }
        uint64_t rom = strtoull(rom_hex, NULL, 16);
        if (config_store_set_group(&s_cfg, rom, group) == ESP_OK) {
            char l[64];
            snprintf(l, sizeof(l), "OK,SET_GROUP,%016" PRIX64 ",%s", rom, group);
            uart_console_send_line(l);
        } else {
            uart_console_send_line("ERR,group map is full (CFG_MAX_SENSORS)");
        }

    } else if (strcasecmp(cmd, "LIST_GROUP") == 0) {
        send_group_list();

    } else if (strcasecmp(cmd, "SYNC") == 0) {
        uint64_t epoch_ms = strtoull(rest, NULL, 10);
        if (epoch_ms == 0) {
            uart_console_send_line("ERR,usage: SYNC <epoch_ms>");
            return;
        }
        time_sync_set_reference(epoch_ms);
        uart_console_send_line("OK,SYNC");

    } else if (strcasecmp(cmd, "GET_STATUS") == 0) {
        send_status();

    } else if (strcasecmp(cmd, "SCAN") == 0) {
        do_scan();

    } else if (strcasecmp(cmd, "SAVE") == 0) {
        if (config_store_save(&s_cfg) == ESP_OK) {
            uart_console_send_line("OK,SAVE");
        } else {
            uart_console_send_line("ERR,SAVE failed");
        }

    } else if (strcasecmp(cmd, "HELP") == 0) {
        print_help();

    } else {
        char l[64];
        snprintf(l, sizeof(l), "ERR,unknown command '%.20s' - try HELP", cmd);
        uart_console_send_line(l);
    }
}

// ---------------------------------------------------------------------------
// Telemetry loop
// ---------------------------------------------------------------------------

static void telemetry_task(void *arg)
{
    while (1) {
        BUS_LOCK();   // held through the emit loop too, so a SCAN can't reshuffle s_sensors mid-print
        onewire_read_all_sensors(s_sensors, s_sensor_count, s_cfg.accuracy);

        uint64_t ts = time_sync_now_ms();
        int fault_count = 0;

        char line[128];
        for (int i = 0; i < s_sensor_count; i++) {
            sensor_reading_t *s = &s_sensors[i];
            const char *label = config_store_find_label(&s_cfg, s->rom_code);

            snprintf(line, sizeof(line), "T,%" PRIu64 ",%016" PRIX64 ",%s,%.4f,%d,%s,%u",
                     ts, s->rom_code, label ? label : "-", s->temperature_c,
                     s->fault != SENSOR_FAULT_NONE ? 1 : 0, onewire_fault_str(s->fault),
                     s->bus_segment);
            uart_console_send_line(line);

            if (s->fault != SENSOR_FAULT_NONE) {
                fault_count++;
                ESP_LOGE(TAG, "Sensor %016" PRIX64 " (%s): fault=%s temp=%.4f (fault_count=%lu)",
                         s->rom_code, label ? label : "-", onewire_fault_str(s->fault),
                         s->temperature_c, (unsigned long)s->fault_count);
            }
        }

        snprintf(line, sizeof(line), "C,%" PRIu64 ",%d,%d,%s", ts, s_sensor_count, fault_count,
                 time_sync_is_synced() ? "synced" : "unsynced");
        uart_console_send_line(line);

        set_status_led(s_sensor_count > 0 && fault_count == 0);
        BUS_UNLOCK();

        vTaskDelay(pdMS_TO_TICKS(s_cfg.telemetry_interval_ms));
    }
}

// ---------------------------------------------------------------------------
// Entry point
// ---------------------------------------------------------------------------

void app_main(void)
{
    ESP_LOGI(TAG, "Coil array 1-Wire thermal monitor starting...");
    s_bus_lock = xSemaphoreCreateMutex();

    gpio_config_t led_cfg = {
        .pin_bit_mask = 1ULL << STATUS_LED_GPIO,
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&led_cfg));
    set_status_led(false); // off until the first scan reports sensor presence

    uint8_t mac[6];
    if (esp_efuse_mac_get_default(mac) == ESP_OK) {
        snprintf(s_chip_id_hex, sizeof(s_chip_id_hex), "%02X%02X%02X%02X%02X%02X",
                 mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    }

    ESP_ERROR_CHECK(config_store_init(&s_cfg));
    time_sync_init();
    uart_console_init();
    uart_console_set_command_handler(handle_command);

    do_scan();

    char boot_line[64];
    snprintf(boot_line, sizeof(boot_line), "EVT,BOOT_COMPLETE,chip_id=%s", s_chip_id_hex);
    uart_console_send_line(boot_line);
    print_help();

    xTaskCreate(telemetry_task, "telemetry_task", 4096, NULL, 5, NULL);

    // app_main can return on ESP-IDF (its task is cleaned up automatically);
    // all real work continues in telemetry_task and uart_rx_task.
}
