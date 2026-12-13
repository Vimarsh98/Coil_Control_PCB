#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ---------------------------------------------------------------------------
// Two UART links, mirroring onewire_project's uart_console.h pattern:
//
//   UART_CONSOLE_PORT (UART0) -- U1's onboard USB-serial bridge. The
//                                 coil_Control GUI's "U1" connection talks
//                                 to this port. All of U1's own OK/ERR/K/CK/
//                                 etc. replies go out here.
//
//   UART_U9_LINK_PORT (UART2) -- the board's RXP/TXP pair (schematic-
//                                 confirmed fixed hardware UART2 pins on
//                                 ESP32: GPIO16=RX2, GPIO17=TX2), routed
//                                 through J1 directly to U9 (onewire_project).
//                                 U1 is a transparent relay across this link:
//                                   GUI -> U1:  "U9,<raw command>"
//                                       -> U1 forwards <raw command> to U9
//                                          verbatim over UART2.
//                                   U9 -> U1 (any line received on UART2)
//                                       -> U1 forwards it to the GUI over
//                                          UART0 as "U9RX,<line>".
//                                 This means the GUI only needs ONE serial
//                                 connection (to U1) to get both coil control
//                                 and U9's temperature telemetry -- U9's own
//                                 USB port is only needed if you want to
//                                 bypass U1 and talk to U9 directly (bench
//                                 testing U9 on its own, GUI's "Direct COM"
//                                 mode on the U9 tab).
// ---------------------------------------------------------------------------

#define UART_CONSOLE_PORT     UART_NUM_0
#define UART_CONSOLE_BAUD     115200

#define UART_U9_LINK_PORT     UART_NUM_2
#define UART_U9_LINK_TXD_GPIO 17   // TX2 - fixed ESP32 hardware UART2 pin, net "TXP"
#define UART_U9_LINK_RXD_GPIO 16   // RX2 - fixed ESP32 hardware UART2 pin, net "RXP"
#define UART_U9_LINK_BAUD     115200   // must match onewire_project's UART_DATA_BAUD

#define UART_LINE_MAX_LEN     256

typedef void (*uart_command_cb_t)(const char *line);

// Initializes both UARTs and starts both background reader tasks.
void uart_console_init(void);

// Sends one line (newline appended) to the GUI over UART0.
void uart_console_send_line(const char *line);

// Registers the callback invoked for every complete line received from the
// GUI on UART0 (U1's own commands -- the "U9,..." relay prefix is handled
// by this module before your callback ever sees it, since it's not one of
// U1's own commands).
void uart_console_set_command_handler(uart_command_cb_t cb);

// Forwards one raw command line to U9 over UART2, verbatim (no reformatting
// -- U9's own command syntax is space-delimited, not comma-delimited like
// U1's, so this must not touch the string's internal structure).
void uart_console_send_to_u9(const char *line);

#ifdef __cplusplus
}
#endif
