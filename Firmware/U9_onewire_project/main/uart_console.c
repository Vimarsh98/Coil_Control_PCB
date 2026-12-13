#include <string.h>
#include "uart_console.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "uart_console";

#define RX_BUF_SIZE  1024
#define TX_BUF_SIZE  1024

static uart_command_cb_t s_cmd_cb = NULL;
static volatile int64_t s_last_usb_activity_us = -1;
#define USB_ACTIVITY_WINDOW_US   (30LL * 1000 * 1000)  // stay "active" 30 s after last input

// Per-port line accumulation buffers (commands can arrive byte-by-byte).
static char s_line_buf_debug[UART_LINE_MAX_LEN];
static int  s_line_len_debug = 0;
static char s_line_buf_data[UART_LINE_MAX_LEN];
static int  s_line_len_data = 0;

static void feed_line_assembler(char *buf, int *len, uint8_t byte)
{
    if (byte == '\n' || byte == '\r') {
        if (*len > 0) {
            buf[*len] = '\0';
            if (s_cmd_cb) {
                s_cmd_cb(buf);
            }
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
        // --- Debug/USB port (UART0) ---
        int n = uart_read_bytes(UART_DEBUG_PORT, chunk, sizeof(chunk), pdMS_TO_TICKS(20));
        if (n > 0) {
            s_last_usb_activity_us = esp_timer_get_time();
            for (int i = 0; i < n; i++) {
                feed_line_assembler(s_line_buf_debug, &s_line_len_debug, chunk[i]);
            }
        }

        // --- Data port (UART2, RXP/TXP to host) ---
        n = uart_read_bytes(UART_DATA_PORT, chunk, sizeof(chunk), pdMS_TO_TICKS(20));
        if (n > 0) {
            for (int i = 0; i < n; i++) {
                feed_line_assembler(s_line_buf_data, &s_line_len_data, chunk[i]);
            }
        }
    }
}

void uart_console_init(void)
{
    // --- UART0: debug / USB ---
    uart_config_t debug_cfg = {
        .baud_rate = UART_DEBUG_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(UART_DEBUG_PORT, RX_BUF_SIZE, TX_BUF_SIZE, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_DEBUG_PORT, &debug_cfg));
    // Default UART0 pins are already wired to the onboard USB bridge -- no uart_set_pin() needed.

    // --- UART2: RXP/TXP data link to host ---
    uart_config_t data_cfg = {
        .baud_rate = UART_DATA_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(UART_DATA_PORT, RX_BUF_SIZE, TX_BUF_SIZE, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_DATA_PORT, &data_cfg));
    ESP_ERROR_CHECK(uart_set_pin(UART_DATA_PORT, UART_DATA_TXD_GPIO, UART_DATA_RXD_GPIO,
                                  UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    xTaskCreate(uart_rx_task, "uart_rx_task", 4096, NULL, 10, NULL);

    ESP_LOGI(TAG, "UART console ready: data=UART%d (TX=%d/RX=%d) @ %d baud, debug=UART%d @ %d baud",
             UART_DATA_PORT, UART_DATA_TXD_GPIO, UART_DATA_RXD_GPIO, UART_DATA_BAUD,
             UART_DEBUG_PORT, UART_DEBUG_BAUD);
}

void uart_console_send_line(const char *line)
{
    size_t len = strlen(line);
    uart_write_bytes(UART_DATA_PORT, line, len);
    uart_write_bytes(UART_DATA_PORT, "\r\n", 2);

    if (uart_console_is_usb_active()) {
        uart_write_bytes(UART_DEBUG_PORT, line, len);
        uart_write_bytes(UART_DEBUG_PORT, "\r\n", 2);
    }
}

void uart_console_set_command_handler(uart_command_cb_t cb)
{
    s_cmd_cb = cb;
}

bool uart_console_is_usb_active(void)
{
    if (s_last_usb_activity_us < 0) {
        return false;
    }
    return (esp_timer_get_time() - s_last_usb_activity_us) < USB_ACTIVITY_WINDOW_US;
}
