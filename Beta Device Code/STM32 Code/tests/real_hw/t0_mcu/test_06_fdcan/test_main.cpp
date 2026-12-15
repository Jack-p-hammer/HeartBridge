// test_06_fdcan
// Tier 0 (MCU board and ST-LINK only): the FDCAN1 controller in internal loopback, with motor.cpp's bit timing
// (1 Mbps arbitration, 5 Mbps data, from the 170 MHz PCLK1). No transceiver or bus is needed: the controller receives
// its own frames.
//
// Three kinds of frame, FRAMES_PER_KIND of each, every one checked byte for byte: classic CAN (8 bytes), CAN-FD
// (64 bytes, all at 1 Mbps) and CAN-FD with bit rate switching (64 bytes, data at 5 Mbps). The moteus's replies use the
// last. Each frame's round trip is timed: the bit-rate-switched frames must come back several times faster than the
// plain FD ones, which shows the 5 Mbps data phase really runs.
//
// The transceiver and the real bus are tier 2's job (with the moteus).
#include <Arduino.h>
#include <unity.h>

#include "bench.h"

namespace {

// Bit timing, as motor.cpp: 17 time quanta per bit (1 + 12 + 4), sampling at 76%
constexpr uint32_t NOMINAL_PRESCALER = 10;  // 170 MHz / 10 / 17 = 1 Mbps
constexpr uint32_t DATA_PRESCALER = 2;      // 170 MHz / 2 / 17 = 5 Mbps
constexpr uint32_t TIME_SEG1 = 12;
constexpr uint32_t TIME_SEG2 = 4;
constexpr uint32_t SYNC_JUMP_WIDTH = 4;

constexpr int FRAMES_PER_KIND = 3000;
constexpr uint32_t FRAME_TIMEOUT_US = 5000;

FDCAN_HandleTypeDef _can = {};

struct Kind {
    const char* name;  // for the metrics
    uint32_t fd_format;
    uint32_t brs;
    uint32_t dlc;      // the header's DataLength code
    int bytes;
};
const Kind KINDS[] = {
    {"classic", FDCAN_CLASSIC_CAN, FDCAN_BRS_OFF, FDCAN_DLC_BYTES_8, 8},
    {"fd", FDCAN_FD_CAN, FDCAN_BRS_OFF, FDCAN_DLC_BYTES_64, 64},
    {"fd_brs", FDCAN_FD_CAN, FDCAN_BRS_ON, FDCAN_DLC_BYTES_64, 64},
};

float _average_us[3] = {};

struct Result {
    int ok = 0;
    int lost = 0;      // never came back
    int corrupt = 0;   // came back different
    float average_us = 0.0f;
};

Result _run(const Kind& kind) {
    Result result;
    uint8_t tx_data[64];
    uint8_t rx_data[64];
    uint64_t total_cycles = 0;
    const uint32_t timeout_cycles = SystemCoreClock / 1000000 * FRAME_TIMEOUT_US;

    for (int n = 0; n < FRAMES_PER_KIND; n++) {
        FDCAN_TxHeaderTypeDef tx = {};
        tx.Identifier = static_cast<uint32_t>(n) & 0x7FF;
        tx.IdType = FDCAN_STANDARD_ID;
        tx.TxFrameType = FDCAN_DATA_FRAME;
        tx.DataLength = kind.dlc;
        tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
        tx.BitRateSwitch = kind.brs;
        tx.FDFormat = kind.fd_format;
        tx.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
        tx.MessageMarker = 0;
        for (int i = 0; i < kind.bytes; i++) {
            tx_data[i] = static_cast<uint8_t>(n * 7 + i * 13);
        }

        const uint32_t start = bench::cycles();
        if (HAL_FDCAN_AddMessageToTxFifoQ(&_can, &tx, tx_data) != HAL_OK) {
            result.lost++;
            continue;
        }
        bool arrived = false;
        while (bench::cycles() - start < timeout_cycles) {
            if (HAL_FDCAN_GetRxFifoFillLevel(&_can, FDCAN_RX_FIFO0) > 0) {
                arrived = true;
                break;
            }
        }
        total_cycles += bench::cycles() - start;
        if (!arrived) {
            result.lost++;
            continue;
        }
        FDCAN_RxHeaderTypeDef rx = {};
        if (HAL_FDCAN_GetRxMessage(&_can, FDCAN_RX_FIFO0, &rx, rx_data) != HAL_OK) {
            result.lost++;
            continue;
        }
        const bool same = rx.Identifier == tx.Identifier && rx.DataLength == tx.DataLength &&
                          rx.FDFormat == tx.FDFormat && rx.BitRateSwitch == tx.BitRateSwitch &&
                          memcmp(rx_data, tx_data, kind.bytes) == 0;
        if (same) {
            result.ok++;
        } else {
            result.corrupt++;
        }
    }
    result.average_us = bench::cycles_to_us(static_cast<uint32_t>(total_cycles / FRAMES_PER_KIND));
    return result;
}

}  // namespace


void test_fdcan_starts_in_loopback() {
    __HAL_RCC_FDCAN_CLK_ENABLE();
    _can.Instance = FDCAN1;
    _can.Init.ClockDivider = FDCAN_CLOCK_DIV1;
    _can.Init.FrameFormat = FDCAN_FRAME_FD_BRS;
    _can.Init.Mode = FDCAN_MODE_INTERNAL_LOOPBACK;
    _can.Init.AutoRetransmission = DISABLE;
    _can.Init.TransmitPause = DISABLE;
    _can.Init.ProtocolException = DISABLE;
    _can.Init.NominalPrescaler = NOMINAL_PRESCALER;
    _can.Init.NominalSyncJumpWidth = SYNC_JUMP_WIDTH;
    _can.Init.NominalTimeSeg1 = TIME_SEG1;
    _can.Init.NominalTimeSeg2 = TIME_SEG2;
    _can.Init.DataPrescaler = DATA_PRESCALER;
    _can.Init.DataSyncJumpWidth = SYNC_JUMP_WIDTH;
    _can.Init.DataTimeSeg1 = TIME_SEG1;
    _can.Init.DataTimeSeg2 = TIME_SEG2;
    _can.Init.StdFiltersNbr = 0;
    _can.Init.ExtFiltersNbr = 0;
    _can.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
    TEST_ASSERT_EQUAL_MESSAGE(HAL_OK, HAL_FDCAN_Init(&_can), "HAL_FDCAN_Init failed");
    TEST_ASSERT_EQUAL(HAL_OK, HAL_FDCAN_ConfigGlobalFilter(&_can, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO0,
                                                           FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE));
    TEST_ASSERT_EQUAL(HAL_OK, HAL_FDCAN_ConfigTxDelayCompensation(&_can, DATA_PRESCALER * TIME_SEG1, 0));
    TEST_ASSERT_EQUAL(HAL_OK, HAL_FDCAN_EnableTxDelayCompensation(&_can));
    TEST_ASSERT_EQUAL_MESSAGE(HAL_OK, HAL_FDCAN_Start(&_can), "HAL_FDCAN_Start failed");
}


void _test_kind(int index) {
    TEST_ASSERT_EQUAL_PTR_MESSAGE(FDCAN1, _can.Instance, "FDCAN didn't start");
    const Kind& kind = KINDS[index];
    const Result result = _run(kind);
    char name[40];
    snprintf(name, sizeof(name), "%s_frames_ok", kind.name);
    bench::metric(name, result.ok, "count");
    snprintf(name, sizeof(name), "%s_round_trip_us", kind.name);
    bench::metric(name, result.average_us, "us");
    if (result.lost || result.corrupt) {
        bench::info("%s: %d lost, %d corrupt of %d", kind.name, result.lost, result.corrupt, FRAMES_PER_KIND);
    }
    _average_us[index] = result.average_us;
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, result.lost, "frames lost");
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, result.corrupt, "frames came back different");
    TEST_ASSERT_EQUAL_INT(FRAMES_PER_KIND, result.ok);
}

void test_classic_frames() { _test_kind(0); }
void test_fd_frames() { _test_kind(1); }
void test_fd_frames_with_bit_rate_switching() { _test_kind(2); }


// 64 data bytes at 5 Mbps instead of 1 Mbps: the switched frames must be much faster (about 3.5x, the arbitration
// phase stays at 1 Mbps)
void test_bit_rate_switching_is_faster() {
    TEST_ASSERT_TRUE(_average_us[1] > 0.0f && _average_us[2] > 0.0f);
    const float speedup = _average_us[1] / _average_us[2];
    bench::metric("brs_speedup", speedup, "x");
    TEST_ASSERT_TRUE_MESSAGE(speedup > 2.0f, "bit-rate-switched frames aren't faster: is the 5 Mbps data phase on?");
}


void test_no_bus_errors() {
    FDCAN_ErrorCountersTypeDef counters = {};
    FDCAN_ProtocolStatusTypeDef status = {};
    HAL_FDCAN_GetErrorCounters(&_can, &counters);
    HAL_FDCAN_GetProtocolStatus(&_can, &status);
    bench::metric("tx_error_count", counters.TxErrorCnt, "count");
    bench::metric("rx_error_count", counters.RxErrorPassive ? 128 : counters.RxErrorCnt, "count");
    bench::metric("bus_off", status.BusOff, "bit");
    HAL_FDCAN_Stop(&_can);
    HAL_FDCAN_DeInit(&_can);
    TEST_ASSERT_EQUAL_UINT32(0, counters.TxErrorCnt);
    TEST_ASSERT_EQUAL_UINT32(0, counters.RxErrorCnt);
    TEST_ASSERT_EQUAL_UINT32(0, status.BusOff);
}


void setup() {
    bench::begin("test_06_fdcan");
    UNITY_BEGIN();
    RUN_TEST(test_fdcan_starts_in_loopback);
    RUN_TEST(test_classic_frames);
    RUN_TEST(test_fd_frames);
    RUN_TEST(test_fd_frames_with_bit_rate_switching);
    RUN_TEST(test_bit_rate_switching_is_faster);
    RUN_TEST(test_no_bus_errors);
    UNITY_END();
    bench::end();
}


void loop() {}
