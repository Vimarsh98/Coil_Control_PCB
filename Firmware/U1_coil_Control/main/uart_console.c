#include <string.h>
#include <stdio.h>
#include "uart_console.h"
#include "temp_db.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

static const char *TAG = "uart_console";

#define RX_BUF_SIZE  1024
#define TX_BUF_SIZE  1024

static uart_command_cb_t s_cmd_cb = NULL;

// Per-port line accumulation buffers (commands/telemetry can arrive byte-by-byte).
static char s_line_buf_console[UART_LINE_MAX_LEN];
static int  s_line_len_console = 0;
static char s_line_buf_u9[UART_LINE_MAX_LEN];
static int  s_line_len_u9 = 0;

static void handle_console_line(char *line)
{
    if (s_cmd_cb) {
        s_cmd_cb(line);
    }
}

static void handle_u9_line(char *line)
{
    // U9's periodic T/C telemetry goes into U1's local temperature table
    // (temp_db) -- no UART0 write, so this task never blocks behind the
    // coil telemetry and never loses U9 lines. The GUI polls the table with
    // GET_TEMPS. Everything else (STATUS, OK, ERR, IDMAP, ...) is a reply to
    // a "U9,<cmd>" the GUI sent, and is still relayed as before.
    if (temp_db_ingest_u9_line(line)) {
        return;
    }
    // Relay verbatim to the GUI, tagged so it can be told apart from U1's
    // own K/CK/OK/ERR/etc. replies on the same UART0 stream.
    char out[UART_LINE_MAX_LEN + 8];
    snprintf(out, sizeof(out), "U9RX,%s", line);
    uart_console_send_line(out);
}

static void feed_line_assembler(char *buf, int *len, uint8_t byte, void (*on_line)(char *))
{
    if (byte == '\n' || byte == '\r') {
        if (*len > 0) {
            buf[*len] = '\0';
            on_line(buf);
            *len = 0;
        }
        return;
    }
    if (*len < UART_LINE_MAX_LEN - 1) {
        buf[(*len)++] = (char)byte;
    } else {
        ESP_LOGW(TAG, "Incoming line too long - dropping (increase UART_LINE_MAX_LEN if needed)");
        *len = 0;
    }
}

static void uart_rx_task(void *arg)
{
    uint8_t chunk[64];
    while (1) {
        int n = uart_read_bytes(UART_CONSOLE_PORT, chunk, sizeof(chunk), pdMS_TO_TICKS(20));
        for (int i = 0; i < n; i++) {
            feed_line_assembler(s_line_buf_console, &s_line_len_console, chunk[i], handle_console_line);
        }

        n = uart_read_bytes(UART_U9_LINK_PORT, chunk, sizeof(chunk), pdMS_TO_TICKS(20));
        for (int i = 0; i < n; i++) {
            feed_line_assembler(s_line_buf_u9, &s_line_len_u9, chunk[i], handle_u9_line);
        }
    }
}

void uart_console_init(void)
{
    temp_db_init();
    uart_config_t console_cfg = {
        .baud_rate = UART_CONSOLE_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(UART_CONSOLE_PORT, RX_BUF_SIZE, TX_BUF_SIZE, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_CONSOLE_PORT, &console_cfg));
    // Default UART0 pins are already wired to the onboard USB bridge -- no uart_set_pin() needed.

    uart_config_t u9_cfg = {
        .baud_rate = UART_U9_LINK_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(UART_U9_LINK_PORT, RX_BUF_SIZE, TX_BUF_SIZE, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_U9_LINK_PORT, &u9_cfg));
    ESP_ERROR_CHECK(uart_set_pin(UART_U9_LINK_PORT, UART_U9_LINK_TXD_GPIO, UART_U9_LINK_RXD_GPIO,
                                  UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    // While U1 resets/boots, TX2 (GPIO17) glitches and U9 receives junk
    // bytes that sit in its line buffer, corrupting the first relayed
    // command ("ERR,unknown command '?GET_STATUS'"). A bare CRLF terminates
    // that partial line so the next real command arrives clean.
    vTaskDelay(pdMS_TO_TICKS(5));
    uart_write_bytes(UART_U9_LINK_PORT, "\r\n", 2);

    xTaskCreate(uart_rx_task, "uart_rx_task", 4096, NULL, 10, NULL);
    ESP_LOGI(TAG, "UART console ready: console=UART%d @ %d baud, U9 link=UART%d (TX=%d/RX=%d) @ %d baud",
             UART_CONSOLE_PORT, UART_CONSOLE_BAUD, UART_U9_LINK_PORT,
             UART_U9_LINK_TXD_GPIO, UART_U9_LINK_RXD_GPIO, UART_U9_LINK_BAUD);
}

void uart_console_send_line(const char *line)
{
    // One uart_write_bytes() call per line (it is internally locked per call),
    // so lines from the control task and the U9 relay task can't interleave
    // between the text and its CRLF.
    char buf[UART_LINE_MAX_LEN + 16];
    int n = snprintf(buf, sizeof(buf), "%s\r\n", line);
    if (n < 0) return;
    if (n >= (int)sizeof(buf)) n = sizeof(buf) - 1;
    uart_write_bytes(UART_CONSOLE_PORT, buf, n);
}

void uart_console_send_to_u9(const char *line)
{
    uart_write_bytes(UART_U9_LINK_PORT, line, strlen(line));
    uart_write_bytes(UART_U9_LINK_PORT, "\r\n", 2);
}

void uart_console_set_command_handler(uart_command_cb_t cb)
{
    s_cmd_cb = cb;
}
