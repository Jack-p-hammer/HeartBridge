// test_00_identity
// Tier 0 (MCU board and ST-LINK only): which chip is on the board, and how its option bytes are set.
//
// Every value is also printed as a METRIC for run_bench.py's record of the board. The ID registers can't tell a G431
// from a G441 (both are 0x468), so this checks the family, flash size and package.
#include <Arduino.h>
#include <unity.h>

#include "bench.h"
#include "stm32g4xx_ll_utils.h"

namespace {

constexpr uint32_t EXPECTED_DEV_ID = 0x468;  // STM32G431xx/G441xx, DBGMCU_IDCODE (RM0440)
constexpr uint32_t EXPECTED_FLASH_KB = 128;  // the VB in STM32G431VBT6
constexpr uint32_t RDP_LEVEL_0 = 0xAA;       // readout protection off: the ST-LINK can read and reflash the chip

uint32_t _option_bit(uint32_t mask) {
    return (FLASH->OPTR & mask) ? 1 : 0;
}

}  // namespace


void test_device_id_is_g431_family() {
    bench::metric("dev_id", HAL_GetDEVID(), "hex");
    bench::metric("rev_id", HAL_GetREVID(), "hex");
    TEST_ASSERT_EQUAL_HEX32_MESSAGE(EXPECTED_DEV_ID, HAL_GetDEVID(), "not an STM32G431/G441");
}


void test_flash_is_128_kb() {
    const uint32_t flash_kb = *reinterpret_cast<const uint16_t*>(FLASHSIZE_BASE);
    bench::metric("flash_kb", flash_kb, "KB");
    TEST_ASSERT_EQUAL_UINT32(EXPECTED_FLASH_KB, flash_kb);
}


void test_package_is_lqfp100() {
    const uint32_t package = LL_GetPackageType();
    bench::metric("package", package, "code");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(LL_UTILS_PACKAGETYPE_LQFP100, package, "package isn't LQFP100");
}


void test_readout_protection_is_off() {
    const uint32_t rdp = FLASH->OPTR & FLASH_OPTR_RDP_Msk;
    bench::metric("rdp", rdp, "hex");
    TEST_ASSERT_EQUAL_HEX32_MESSAGE(RDP_LEVEL_0, rdp, "readout protection is on: reflashing will need a mass erase");
}


// BOOT0 comes from the pin (the MCU board's BOOT0 button), not from an option bit
void test_boot0_follows_the_button() {
    bench::metric("nboot0", _option_bit(FLASH_OPTR_nBOOT0), "bit");
    bench::metric("nswboot0", _option_bit(FLASH_OPTR_nSWBOOT0), "bit");
    bench::metric("nboot1", _option_bit(FLASH_OPTR_nBOOT1), "bit");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, _option_bit(FLASH_OPTR_nSWBOOT0),
                                     "nSWBOOT0 is 0: BOOT0 comes from the nBOOT0 option bit, so the BOOT0 button "
                                     "does nothing");
}


// The independent watchdog only starts when firmware starts it. With the hardware watchdog option, it would start at
// every reset, and the app (which never reloads it) would reset every few hundred milliseconds
void test_watchdog_is_software_started() {
    bench::metric("iwdg_sw", _option_bit(FLASH_OPTR_IWDG_SW), "bit");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, _option_bit(FLASH_OPTR_IWDG_SW),
                                     "IWDG_SW is 0: the hardware watchdog starts at reset");
}


// Recorded for the board's record, nothing to assert yet
void test_record_other_option_bytes() {
    bench::metric("bor_level", (FLASH->OPTR & FLASH_OPTR_BOR_LEV_Msk) >> FLASH_OPTR_BOR_LEV_Pos, "level");
    bench::metric("nrst_mode", (FLASH->OPTR & FLASH_OPTR_NRST_MODE_Msk) >> FLASH_OPTR_NRST_MODE_Pos, "code");
    bench::metric("sram_parity_check", _option_bit(FLASH_OPTR_SRAM_PE) ? 0 : 1, "bit");  // SRAM_PE is active low
    bench::metric("sysclk_hz", HAL_RCC_GetSysClockFreq(), "Hz");
    TEST_PASS();
}


void setup() {
    bench::begin("test_00_identity");
    UNITY_BEGIN();
    RUN_TEST(test_device_id_is_g431_family);
    RUN_TEST(test_flash_is_128_kb);
    RUN_TEST(test_package_is_lqfp100);
    RUN_TEST(test_readout_protection_is_off);
    RUN_TEST(test_boot0_follows_the_button);
    RUN_TEST(test_watchdog_is_software_started);
    RUN_TEST(test_record_other_option_bytes);
    UNITY_END();
    bench::end();
}


void loop() {}
