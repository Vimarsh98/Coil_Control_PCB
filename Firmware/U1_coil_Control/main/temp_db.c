#include <string.h>
#include <stdlib.h>
#include "temp_db.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_timer.h"

static temp_db_entry_t s_entries[TEMP_DB_MAX_SENSORS];
static int             s_count = 0;
static temp_db_cycle_t s_cycle = {0};
static SemaphoreHandle_t s_lock = NULL;

void temp_db_init(void)
{
    if (!s_lock) s_lock = xSemaphoreCreateMutex();
}

// Splits a comma-separated copy of `line` in place into at most max fields.
static int split_csv(char *buf, char **fields, int max)
{
    int n = 0;
    char *p = buf;
    while (n < max) {
        fields[n++] = p;
        char *comma = strchr(p, ',');
        if (!comma) break;
        *comma = '\0';
        p = comma + 1;
    }
    return n;
}

static bool is_hex16(const char *s)
{
    if (strlen(s) != 16) return false;
    for (int i = 0; i < 16; i++) {
        char c = s[i];
        if (!((c >= '0' && c <= '9') || (c >= 'A' && c <= 'F') || (c >= 'a' && c <= 'f'))) return false;
    }
    return true;
}

bool temp_db_ingest_u9_line(const char *line)
{
    if (!s_lock) return false;
    bool is_t = (line[0] == 'T' && line[1] == ',');
    bool is_c = (line[0] == 'C' && line[1] == ',');
    if (!is_t && !is_c) return false;

    char buf[160];
    strncpy(buf, line, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = '\0';
    char *f[10];
    int n = split_csv(buf, f, 10);
    int64_t now = esp_timer_get_time();

    if (is_t) {
        // T,<ts>,<rom>,<label>,<temp>,<fault>,<fault_name>,<seg>
        if (n < 8 || !is_hex16(f[2])) return true;   // malformed: swallow, don't relay garbage
        xSemaphoreTake(s_lock, portMAX_DELAY);
        int idx = -1;
        for (int i = 0; i < s_count; i++) {
            if (strcmp(s_entries[i].rom, f[2]) == 0) { idx = i; break; }
        }
        if (idx < 0 && s_count < TEMP_DB_MAX_SENSORS) idx = s_count++;
        if (idx >= 0) {
            temp_db_entry_t *e = &s_entries[idx];
            strncpy(e->rom, f[2], sizeof(e->rom) - 1);
            e->rom[sizeof(e->rom) - 1] = '\0';
            e->temp_c = strtof(f[4], NULL);
            e->fault = atoi(f[5]) != 0;
            strncpy(e->fault_str, f[6], sizeof(e->fault_str) - 1);
            e->fault_str[sizeof(e->fault_str) - 1] = '\0';
            e->bus_segment = (uint8_t)atoi(f[7]);
            e->u9_ts_ms = strtoull(f[1], NULL, 10);
            e->rx_time_us = now;
        }
        xSemaphoreGive(s_lock);
    } else {
        // C,<ts>,<sensor_count>,<fault_count>,<synced|unsynced>
        if (n < 5) return true;
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_cycle.valid = true;
        s_cycle.u9_ts_ms = strtoull(f[1], NULL, 10);
        s_cycle.sensor_count = atoi(f[2]);
        s_cycle.fault_count = atoi(f[3]);
        s_cycle.synced = (strcmp(f[4], "synced") == 0);
        s_cycle.rx_time_us = now;
        xSemaphoreGive(s_lock);
    }
    return true;
}

int temp_db_snapshot(temp_db_entry_t *out, int max, temp_db_cycle_t *cycle_out)
{
    if (!s_lock) return 0;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    int n = s_count < max ? s_count : max;
    memcpy(out, s_entries, n * sizeof(temp_db_entry_t));
    if (cycle_out) *cycle_out = s_cycle;
    xSemaphoreGive(s_lock);
    return n;
}

void temp_db_clear(void)
{
    if (!s_lock) return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_count = 0;
    memset(&s_cycle, 0, sizeof(s_cycle));
    xSemaphoreGive(s_lock);
}
