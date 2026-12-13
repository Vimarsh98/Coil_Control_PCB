#include "time_sync.h"
#include "esp_timer.h"
#include "esp_log.h"

static const char *TAG = "time_sync";

static uint64_t s_epoch_ms_at_sync = 0;   // host epoch time at the moment of last sync
static int64_t  s_uptime_us_at_sync = 0;  // esp_timer_get_time() at that same moment
static bool     s_synced = false;

void time_sync_init(void)
{
    s_epoch_ms_at_sync = 0;
    s_uptime_us_at_sync = esp_timer_get_time();
    s_synced = false;
    ESP_LOGI(TAG, "Time sync module ready (unsynced - reporting ms-since-boot until host sends SYNC)");
}

void time_sync_set_reference(uint64_t epoch_ms)
{
    s_epoch_ms_at_sync = epoch_ms;
    s_uptime_us_at_sync = esp_timer_get_time();
    s_synced = true;
    ESP_LOGI(TAG, "Time synced to host epoch %llu ms", (unsigned long long)epoch_ms);
}

uint64_t time_sync_now_ms(void)
{
    int64_t elapsed_us = esp_timer_get_time() - s_uptime_us_at_sync;
    uint64_t elapsed_ms = (uint64_t)(elapsed_us / 1000);
    if (s_synced) {
        return s_epoch_ms_at_sync + elapsed_ms;
    }
    // Unsynced: report raw uptime so timestamps are at least monotonic and useful
    // for relative deltas, but callers should check time_sync_is_synced().
    return (uint64_t)(esp_timer_get_time() / 1000);
}

bool time_sync_is_synced(void)
{
    return s_synced;
}
