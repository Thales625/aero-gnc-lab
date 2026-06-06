idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES esp_timer math_helper log i2cdev mpu6050 esp_wifi esp_event esp_netif nvs_flash lwip tmtc flight_logic
)