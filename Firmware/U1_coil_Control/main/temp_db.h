// temp_db -- U1's local copy of U9's latest DS18B20 readings.
//
// U9 streams "T,..." (one per sensor) and "C,..." (cycle summary) lines over
// UART2 on its own schedule. Instead of re-transmitting every one of those
// lines to the GUI as it arrives (which competed with the 21-coil K/CK
// telemetry for UART0 bandwidth and blocked the UART2 reader, losing U9
// lines), the UART2 reader task just stores them here -- a RAM-only table,
// no UART output, never blocks. The GUI then *polls* U1 with "GET_TEMPS"
// whenever it wants the current values.
//
// The 21-coil control task does not touch this module at all.

#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TEMP_DB_MAX_SENSORS  64   // U9 supports 38 (2 x 19); headroom

typedef struct {
    char     rom[17];          // 16 hex chars + NUL
    float    temp_c;
    bool     fault;
    char     fault_str[24];
    uint8_t  bus_segment;
    uint64_t u9_ts_ms;         // U9's own timestamp from the T line
    int64_t  rx_time_us;       // U1 esp_timer time when this entry was last updated
} temp_db_entry_t;

typedef struct {
    bool     valid;            // at least one C line received
    int      sensor_count;
    int      fault_count;
    bool     synced;
    uint64_t u9_ts_ms;
    int64_t  rx_time_us;
} temp_db_cycle_t;

void temp_db_init(void);

// Feed one complete line received from U9. Returns true if the line was a
// T/C telemetry line and has been stored (caller should NOT forward it);
// false for anything else (STATUS, OK, ERR, IDMAP, ...), which the caller
// should keep relaying to the GUI as before.
bool temp_db_ingest_u9_line(const char *line);

// Copies up to max entries into out (sorted by insertion order). Returns
// the number copied. Thread-safe snapshot.
int temp_db_snapshot(temp_db_entry_t *out, int max, temp_db_cycle_t *cycle_out);

// Forgets every stored sensor (e.g. after a U9 SCAN removed some).
void temp_db_clear(void);

#ifdef __cplusplus
}
#endif
