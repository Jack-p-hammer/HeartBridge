idf_component_register(
    SRCS "main.cpp" "board.cpp" "bus.cpp" "display.cpp" "audio.cpp"
    INCLUDE_DIRS "."
    REQUIRES esp_driver_uart esp_driver_jpeg esp_driver_i2s esp_driver_i2c esp_driver_ledc esp_driver_sdmmc
             esp_driver_gpio esp_lcd esp_mm fatfs sdmmc
)

# -Wextra for this component only (ESP-IDF itself builds with -Wall but not -Wextra). No -Wpedantic: ESP-IDF's own headers
# use GCC extensions, which it flags hundreds of times in every file that includes them. The native tests build these
# same files with -Wpedantic against the fakes instead
target_compile_options(${COMPONENT_LIB} PRIVATE -Wextra)
