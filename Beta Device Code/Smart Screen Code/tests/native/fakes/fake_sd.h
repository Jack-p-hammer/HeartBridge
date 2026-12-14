// fake_sd.h
// Native test fake of the microSD card. display.cpp and audio.cpp open their files with fopen("/sdcard/..."), which
// the with_display.h and with_audio.h headers point at fake_sd_fopen(): it opens the same path under fake::sd.root, a
// folder on this computer (a test's own folder of made files, or src/ for the real images and prompts, which are laid
// out as on the card). Nothing opens while the card isn't mounted, or past the mount's limit of open files. Open files
// are counted, so a test can check none is left open, and reads can be made to fail
#pragma once

#include <stdio.h>
#include <string.h>
#include <string>
#include <vector>

namespace fake {

constexpr char SD_MOUNT_POINT[] = "/sdcard/";

struct Sd {
    bool mounted = false;
    std::string root;  // the folder on this computer that stands for the card
    std::vector<std::string> opened;  // every path fopen() was given, in order
    int open_files = 0;
    bool reads_fail = false;  // every fread() reads nothing, as a card error does
    long reads_left = -1;     // if not -1: the bytes fread() reads before the card fails
    int max_files = -1;       // if not -1: the most files open at once, the mount's max_files (esp_vfs_fat.h)
};
inline Sd sd;

}  // namespace fake

inline FILE* fake_sd_fopen(const char* path, const char* mode) {
    fake::sd.opened.push_back(path);
    const size_t mount_length = strlen(fake::SD_MOUNT_POINT);
    if (!fake::sd.mounted || strncmp(path, fake::SD_MOUNT_POINT, mount_length) != 0 ||
        (fake::sd.max_files >= 0 && fake::sd.open_files >= fake::sd.max_files)) {
        return nullptr;
    }
    const std::string host_path = fake::sd.root + "/" + (path + mount_length);
    FILE* file = fopen(host_path.c_str(), mode);
    if (file != nullptr) {
        fake::sd.open_files++;
    }
    return file;
}

inline size_t fake_sd_fread(void* buffer, size_t size, size_t count, FILE* file) {
    if (fake::sd.reads_fail) {
        return 0;
    }
    if (fake::sd.reads_left >= 0) {
        const long wanted = static_cast<long>(size * count);
        count = static_cast<size_t>(wanted < fake::sd.reads_left ? wanted : fake::sd.reads_left) / size;
    }
    const size_t read = fread(buffer, size, count, file);
    if (fake::sd.reads_left >= 0) {
        fake::sd.reads_left -= static_cast<long>(read * size);
    }
    return read;
}

inline int fake_sd_fclose(FILE* file) {
    fake::sd.open_files--;
    return fclose(file);
}
