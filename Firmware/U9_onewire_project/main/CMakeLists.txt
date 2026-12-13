idf_component_register(
    SRCS
        "main.c"
        "onewire_ds18b20.c"
        "config_store.c"
        "uart_console.c"
        "time_sync.c"
    INCLUDE_DIRS "."
    REQUIRES driver esp_timer nvs_flash esp_driver_gpio esp_driver_uart
)
