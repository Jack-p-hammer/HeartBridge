// main.cpp
// HeartBridge beta device smart screen: shows the images and plays the audio prompts the main board's MCU commands
// over RS485 (see ../../SCREEN_PROTOCOL.md). The images and prompts are on the microSD card.
//
// One loop, no tasks of its own: each pass reads and runs commands (bus.h) and tops up the audio (audio.h).
#include "audio.h"
#include "board.h"
#include "bus.h"
#include "config.h"
#include "display.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace {

const char* const TAG = "main";

// Main loop period. Short, so a command's reply goes out soon after it's run. The audio buffer holds far longer
constexpr TickType_t LOOP_DELAY_TICKS = 1;

}  // namespace


// The real-hardware tests ([env:real_hw]) each have their own app_main(). pioarduino builds every file in
// src/CMakeLists.txt into them, this one too, so it steps aside there
#ifndef REAL_HW_TEST
extern "C" void app_main(void) {
    ESP_LOGI(TAG, "HeartBridge smart screen, address %d", SCREEN_ADDRESS);

    // Every part starts even if another fails, so the MCU still gets replies. A command needing a part that didn't
    // start fails with its error (no SD card: ERR,NOFILE)
    const esp_err_t sd_error = board::mount_sd_card();
    if (sd_error != ESP_OK) {
        ESP_LOGE(TAG, "SD card failed to mount: %s", esp_err_to_name(sd_error));
    }
    (void)display::init();  // each logs its own failure
    (void)audio::init();
    if (bus::init() != ESP_OK) {
        ESP_LOGE(TAG, "No RS485, so the MCU can't reach this screen");
    }

    ESP_LOGI(TAG, "Ready");
    while (true) {
        bus::update();
        audio::update();
        vTaskDelay(LOOP_DELAY_TICKS);
    }
}
#endif  // REAL_HW_TEST
