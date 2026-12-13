idf_component_register(
    SRCS
        "main.c"
        "hw_config.c"
        "i2c_bus.c"
        "pca9685.c"
        "ina228.c"
        "ads7828.c"
        "coil.c"
        "config_store.c"
        "uart_console.c"
        "status_led.c"
        "temp_db.c"
    INCLUDE_DIRS "."
    REQUIRES driver esp_timer nvs_flash esp_driver_gpio esp_driver_uart esp_driver_i2c
)
