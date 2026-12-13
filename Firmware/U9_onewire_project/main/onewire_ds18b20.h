#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "config_store.h"

#ifdef __cplusplus
extern "C" {
#endif

// ---------------------------------------------------------------------------
// Hardware pin map for the 1-Wire sensor network.
//
// Two supported hardware variants, selected by ONEWIRE_USE_BUFFERS below:
//
//  - ONEWIRE_USE_BUFFERS = 1 (production coil-array PCB, U9): a single
//    1-Wire master line ("1_WIRE") is split by two NTS0102 level-
//    translator/buffers into two independently gateable physical branches
//    ("1Wire_Buff0" / "1Wire_Buff1"), each driven through its own enable
//    pin ("1Wire_BUFF_EN0" / "1Wire_BUFF_EN1"). Only one buffer is enabled
//    at a time: this keeps each physical segment's bus capacitance low
//    (important with ~19 devices + long wiring per branch) and means a
//    wiring fault on one branch only flags that branch's sensors, not all 38.
//
//  - ONEWIRE_USE_BUFFERS = 0 (bring-up / bench test, no NTS0102 populated):
//    a single DS18B20 (or a short unbuffered chain) wired directly to
//    ONEWIRE_MASTER_GPIO with its own external pull-up to 3.3V. The EN
//    pins are not used or configured at all in this mode.
// ---------------------------------------------------------------------------
#define ONEWIRE_MASTER_GPIO      22   // ESP32 DevKit pin D22 - 1-Wire data line

#define ONEWIRE_USE_BUFFERS      0    // 1 = NTS0102 buffer board populated, 0 = direct-wired bench setup

#if ONEWIRE_USE_BUFFERS
#define ONEWIRE_BUFF_EN0_GPIO    32   // net "1Wire_BUFF_EN0"
#define ONEWIRE_BUFF_EN1_GPIO    33   // net "1Wire_BUFF_EN1"
#define ONEWIRE_NUM_SEGMENTS     2
#else
#define ONEWIRE_NUM_SEGMENTS     1
#endif

typedef enum {
    SENSOR_FAULT_NONE = 0,
    SENSOR_FAULT_CRC,          // scratchpad CRC8 mismatch
    SENSOR_FAULT_BUS,          // no presence pulse / reset failed for this segment
    SENSOR_FAULT_READ_TIMEOUT, // read did not complete
    SENSOR_FAULT_POWER_ON_DEFAULT, // read back DS18B20's 85.0000 C power-on-reset value
    SENSOR_FAULT_OUT_OF_RANGE, // outside -55..+125 C physical sensor range
} sensor_fault_t;

typedef struct {
    uint64_t        rom_code;
    uint8_t         bus_segment;
    float           temperature_c;
    sensor_fault_t  fault;
    uint32_t        fault_count;   // cumulative, since boot
    bool            present;       // false if not seen on the most recent SCAN
} sensor_reading_t;

// Discovers all devices on both bus segments (Skip-ROM search), storing their
// ROM codes and which segment each was found on. Call at startup and whenever
// the user issues SCAN. Returns the number of sensors found (0..CFG_MAX_SENSORS).
int onewire_scan_all_segments(sensor_reading_t *out_sensors, int max_sensors);

// Sets DS18B20 resolution (accuracy) on every discovered sensor, on both segments.
esp_err_t onewire_set_resolution_all(const sensor_reading_t *sensors, int count, temp_accuracy_t accuracy);

// Runs one full telemetry cycle: broadcast Convert T per segment (once each,
// not once per sensor), wait the correct conversion time for the configured
// resolution, then Match-ROM + Read-Scratchpad each sensor individually with
// CRC8 and plausibility checking. Updates temperature_c / fault / fault_count
// in place for every entry in `sensors`.
esp_err_t onewire_read_all_sensors(sensor_reading_t *sensors, int count, temp_accuracy_t accuracy);

// DS18B20 conversion time for a given resolution, per datasheet (Table 2).
uint32_t onewire_conversion_time_ms(temp_accuracy_t accuracy);

// Computes the hardware floor for the telemetry interval: conversion time
// (paid once per segment, in parallel with the other segment's convert-wait)
// plus the serial per-sensor Match-ROM+Read-Scratchpad overhead across all
// discovered sensors, plus a safety margin. This is "the minimum time it can
// operate" that the user asked to have identified automatically.
uint32_t onewire_min_interval_ms(int sensor_count, temp_accuracy_t accuracy);

const char *onewire_fault_str(sensor_fault_t f);

#ifdef __cplusplus
}
#endif
