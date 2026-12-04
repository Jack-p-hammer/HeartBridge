idf_component_register(
    SRCS "main.cpp" "board.cpp" "bus.cpp" "display.cpp" "audio.cpp"
    INCLUDE_DIRS "."
    REQUIRES esp_driver_uart esp_driver_jpeg esp_driver_i2s esp_driver_i2c esp_driver_ledc esp_driver_sdmmc
             esp_driver_gpio esp_lcd esp_mm fatfs sdmmc
)
