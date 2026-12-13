#pragma once
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// U1's onboard status LED -- a simple "firmware is alive and servicing the
// control loop" heartbeat (toggles at a fixed human-visible rate; it is not
// tied 1:1 to individual UART lines, which go by far too fast to see as
// distinct blinks). GPIO2 matches the ESP32-DEVKIT-V1's onboard LED, same
// placeholder convention as onewire_project's GPIO2 status LED on U9 --
// confirm against the schematic before flashing.
//
// User-selectable from the GUI via the "LED_EN,<0|1>" command (see main.c) --
// when disabled the LED is held off and the blink task idles.
#define STATUS_LED_GPIO   2

void status_led_init(bool initially_enabled);
void status_led_set_enabled(bool enabled);
bool status_led_is_enabled(void);

#ifdef __cplusplus
}
#endif
