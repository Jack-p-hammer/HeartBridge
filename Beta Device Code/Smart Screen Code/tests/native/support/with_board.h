// with_board.h
// The real board.cpp, the board's bring-up, on the fakes of the ESP-IDF calls it makes: the LDOs, SDMMC and FAT, LEDC,
// MIPI-DSI and the EK79007 panel, I2C. Those fakes model this board's wiring (which LDO powers the card and the DSI
// PHY, the card on SDMMC slot 0, the backlight lit while its pin is low), so a wrong setting fails as it would on the
// board. Each call is recorded in fake::idf.calls and can be failed with fake::idf.errors (fake_idf.h)
#pragma once

#include "native_test.h"

#include "board.cpp"
