#include "status_led.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define BLINK_PERIOD_MS   400   // on/off half-period -- ~1.25 Hz, clearly visible as a heartbeat
#define IDLE_POLL_MS      200   // how often the task re-checks s_enabled while off

static volatile bool s_enabled = true;

static void blink_task(void *arg)
{
    bool level = false;
    while (1) {
        if (!s_enabled) {
            gpio_set_level(STATUS_LED_GPIO, 0);
            level = false;
            vTaskDelay(pdMS_TO_TICKS(IDLE_POLL_MS));
            continue;
        }
        level = !level;
        gpio_set_level(STATUS_LED_GPIO, level ? 1 : 0);
        vTaskDelay(pdMS_TO_TICKS(BLINK_PERIOD_MS));
    }
}

void status_led_init(bool initially_enabled)
{
    gpio_reset_pin(STATUS_LED_GPIO);
    gpio_set_direction(STATUS_LED_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level(STATUS_LED_GPIO, 0);
    s_enabled = initially_enabled;
    xTaskCreate(blink_task, "status_led_task", 1536, NULL, 2, NULL);
}

void status_led_set_enabled(bool enabled)
{
    s_enabled = enabled;
    if (!enabled) {
        gpio_set_level(STATUS_LED_GPIO, 0);
    }
}

bool status_led_is_enabled(void)
{
    return s_enabled;
}
