#pragma once
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// This board has no RTC battery and no network time source of its own -- the
// host (main ESP32 / PC) is expected to push a "wall clock" reference over
// UART with the SYNC command. Until that happens, timestamps are reported as
// milliseconds-since-boot and flagged as unsynced so downstream logging
// tools don't silently trust an epoch of 0.

// Called once at startup.
void time_sync_init(void);

// Called when a "SYNC <epoch_ms>" command arrives from the host.
// epoch_ms: host wall-clock time in milliseconds since Unix epoch, at the
// instant this command is received.
void time_sync_set_reference(uint64_t epoch_ms);

// Returns the current best-estimate wall-clock time in milliseconds.
// If never synced, returns milliseconds-since-boot instead (see time_sync_is_synced()).
uint64_t time_sync_now_ms(void);

// True once at least one SYNC command has been received (and not e.g. lost across
// a reboot without a fresh sync).
bool time_sync_is_synced(void);

#ifdef __cplusplus
}
#endif
