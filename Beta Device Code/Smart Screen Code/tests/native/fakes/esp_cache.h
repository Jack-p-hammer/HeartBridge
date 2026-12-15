// esp_cache.h
// Native test fake of esp_cache_msync(). A cache-to-memory sync of the frame buffer is what puts drawn pixels on the
// panel: it copies them from fake::lcd.frame to fake::lcd.shown. Every sync is recorded
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <vector>
#include "esp_err.h"
#include "esp_lcd_mipi_dsi.h"

#define ESP_CACHE_MSYNC_FLAG_INVALIDATE (1 << 0)
#define ESP_CACHE_MSYNC_FLAG_UNALIGNED (1 << 1)
#define ESP_CACHE_MSYNC_FLAG_DIR_C2M (1 << 2)
#define ESP_CACHE_MSYNC_FLAG_DIR_M2C (1 << 3)
#define ESP_CACHE_MSYNC_FLAG_TYPE_DATA (1 << 4)

namespace fake {

struct CacheSync {
    const void* addr;
    size_t size;
    int flags;
};

struct Cache {
    std::vector<CacheSync> syncs;
    esp_err_t msync_error = ESP_OK;
};
inline Cache cache;

}  // namespace fake

inline esp_err_t esp_cache_msync(void* addr, size_t size, int flags) {
    if (fake::cache.msync_error != ESP_OK) {
        return fake::cache.msync_error;
    }
    fake::cache.syncs.push_back({addr, size, flags});
    const uint8_t* start = static_cast<const uint8_t*>(addr);
    const uint8_t* frame = reinterpret_cast<const uint8_t*>(fake::lcd.frame.data());
    const size_t frame_bytes = fake::lcd.frame.size() * sizeof(uint16_t);
    if ((flags & ESP_CACHE_MSYNC_FLAG_DIR_C2M) && start >= frame && start + size <= frame + frame_bytes) {
        const size_t first = (start - frame) / sizeof(uint16_t);
        const size_t count = (size + sizeof(uint16_t) - 1) / sizeof(uint16_t);
        for (size_t i = first; i < first + count && i < fake::lcd.frame.size(); i++) {
            fake::lcd.shown[i] = fake::lcd.frame[i];
        }
    }
    return ESP_OK;
}
