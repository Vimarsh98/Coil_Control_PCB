#pragma once
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// ---------------------------------------------------------------------------
// Two UART links:
//
//   UART_NUM_0  -- the ESP32 DevKit's onboard USB-serial bridge (CP2102/CH340).
//                  Always available for flashing/`idf.py monitor`. We use it
//                  as the debug console.
//
//   UART_NUM_2  -- the board's RXP/TXP pair (schematic-confirmed fixed
//                  hardware UART2 pins on ESP32: GPIO16=RX2, GPIO17=TX2),
//                  routed through J1 to the main/host ESP32. This is the
//                  primary telemetry + command link in normal operation.
//
// "Auto-detect USB for debug" caveat: the classic ESP32-WROOM-32 DevKit has
// no native USB and therefore no firmware-visible VBUS-present signal unless
// the board explicitly wires one to a GPIO (none was confirmed on this PCB).
// This module instead auto-detects USB *activity* -- if a terminal on the
// USB port sends anything (e.g. you open `idf.py monitor` and press Enter),
// debug output starts mirroring to UART0 for a rolling window afterwards.
// If your board does add a hardware VBUS-sense GPIO later, replace the body
// of uart_console_is_usb_active() with a plain gpio_get_level() check --
// everything else in this module stays the same.
// ---------------------------------------------------------------------------

#define UART_DATA_PORT      UART_NUM_2
#define UART_DATA_TXD_GPIO  17   // TX2 - fixed ESP32 hardware UART2 pin
#define UART_DATA_RXD_GPIO  16   // RX2 - fixed ESP32 hardware UART2 pin
#define UART_DATA_BAUD      115200

#define UART_DEBUG_PORT     UART_NUM_0
#define UART_DEBUG_BAUD     115200

#define UART_LINE_MAX_LEN   256

typedef void (*uart_command_cb_t)(const char *line);

// Initializes both UARTs and starts the background activity-detector task.
void uart_console_init(void);

// Sends one line (newline appended) out the data port, and also out the
// debug port if USB activity has been detected recently.
void uart_console_send_line(const char *line);

// Registers the callback invoked for every complete line received on either
// UART (commands may legitimately arrive from either the host board via
// UART2, or a human via a USB terminal during bring-up).
void uart_console_set_command_handler(uart_command_cb_t cb);

// True if USB debug activity has been seen recently (see caveat above).
bool uart_console_is_usb_active(void);

#ifdef __cplusplus
}
#endif
