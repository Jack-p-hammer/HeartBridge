// test_13_can_transceiver
// Tier 1 (the MCU board on the main board): FDCAN1 through the main board's CAN transceiver (U8, ATA6563) onto the
// bus, at motor.cpp's 1 Mbps / 5 Mbps timing, with nothing on J14. Tier 0's test_06_fdcan checked the controller alone;
// this checks PD0/PD1, the transceiver, its standby pin (PD3) and the bus around it (R28, R32 split termination).
//
// With no other node on the bus, nothing acknowledges a frame, so every frame ends in an acknowledge error. That's the
// point: the controller reads every bit it sends back through the transceiver (RXD), so a frame that gets as far as
// the acknowledge slot went out onto CANH/CANL and back intact, including the 5 Mbps data phase of a bit-rate-switched
// frame. A broken path shows up earlier, as a bit error: the controller sent a dominant bit and read back recessive.
// The controller logs a bit-rate-switched frame's acknowledge error in its data phase error code, not the nominal one,
// so an acknowledge error in either counts as reaching the acknowledge slot.
// - Transceiver on (standby low): every frame reaches the acknowledge slot, with no data phase error
// - Transceiver in standby (high): it stops driving the bus, so every frame fails with a bit error
// Frames go out once each (no automatic retransmission). The transmit error counter climbs by 8 per frame, which
// FRAMES_PER_KIND keeps short of bus-off.
//
// Needs: the main board only, nothing plugged into J7 to J16 (J14 empty).
#include <Arduino.h>
#include <unity.h>

#include "bench.h"
#include "pins.h"

namespace {

// Bit timing, as motor.cpp: 17 time quanta per bit (1 + 12 + 4), sampling at 76%
constexpr uint32_t NOMINAL_PRESCALER = 10;  // 170 MHz / 10 / 17 = 1 Mbps
constexpr uint32_t DATA_PRESCALER = 2;      // 170 MHz / 2 / 17 = 5 Mbps
constexpr uint32_t TIME_SEG1 = 12;
constexpr uint32_t TIME_SEG2 = 4;
constexpr uint32_t SYNC_JUMP_WIDTH = 4;

constexpr int FRAMES_PER_KIND = 5;          // 4 runs of 5 frames, 8 each on the transmit error counter: 160 of 256
constexpr uint32_t FRAME_TIMEOUT_US = 2000;
constexpr uint32_t STANDBY_SETTLE_US = 100;  // the ATA6563's mode change takes tens of microseconds

FDCAN_HandleTypeDef _can = {};

struct Kind {
    const char* name;
    uint32_t fd_format;
    uint32_t brs;
    uint32_t dlc;
};
const Kind CLASSIC = {"classic", FDCAN_CLASSIC_CAN, FDCAN_BRS_OFF, FDCAN_DLC_BYTES_8};
const Kind FD = {"fd", FDCAN_FD_CAN, FDCAN_BRS_OFF, FDCAN_DLC_BYTES_64};
const Kind FD_BRS = {"fd_brs", FDCAN_FD_CAN, FDCAN_BRS_ON, FDCAN_DLC_BYTES_64};

struct Outcome {
    int reached_ack = 0;   // the frame went round the transceiver up to the acknowledge slot
    int bit_errors = 0;    // the frame came back different from what was sent
    int data_errors = 0;   // any error in the 5 Mbps data phase
    int other = 0;         // any other outcome (stuff, form, CRC error, or no error recorded at all)
};

// The last error codes, read once (reading the protocol status register resets them to "no change")
void _clear_errors() {
    FDCAN_ProtocolStatusTypeDef status = {};
    HAL_FDCAN_GetProtocolStatus(&_can, &status);
}

// Poll the protocol status until the frame's first error shows in either last error code, up to FRAME_TIMEOUT_US.
// Each read resets both codes to "no change", so the read that shows one is the one kept. Returns whether one showed.
// (Waiting for the transmit FIFO to empty instead reads too early: the FIFO's free level can lag the frame just
// queued, so every other frame read as "no change")
bool _wait_for_error(FDCAN_ProtocolStatusTypeDef& status) {
    const uint32_t start = bench::cycles();
    do {
        HAL_FDCAN_GetProtocolStatus(&_can, &status);
        if (status.LastErrorCode != FDCAN_PROTOCOL_ERROR_NO_CHANGE ||
            status.DataLastErrorCode != FDCAN_PROTOCOL_ERROR_NO_CHANGE) {
            return true;
        }
    } while (bench::cycles_to_us(bench::cycles() - start) < FRAME_TIMEOUT_US);
    return false;
}

bool _is_bit_error(uint32_t code) {
    return code == FDCAN_PROTOCOL_ERROR_BIT0 || code == FDCAN_PROTOCOL_ERROR_BIT1;
}

Outcome _send(const Kind& kind) {
    Outcome outcome;
    uint8_t data[64];
    for (int n = 0; n < FRAMES_PER_KIND; n++) {
        FDCAN_TxHeaderTypeDef tx = {};
        tx.Identifier = 0x100 + n;
        tx.IdType = FDCAN_STANDARD_ID;
        tx.TxFrameType = FDCAN_DATA_FRAME;
        tx.DataLength = kind.dlc;
        tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
        tx.BitRateSwitch = kind.brs;
        tx.FDFormat = kind.fd_format;
        tx.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
        for (int i = 0; i < 64; i++) {
            data[i] = static_cast<uint8_t>(0x55 ^ (n * 31 + i * 7));  // plenty of edges
        }
        _clear_errors();
        if (HAL_FDCAN_AddMessageToTxFifoQ(&_can, &tx, data) != HAL_OK) {
            outcome.other++;
            continue;
        }
        FDCAN_ProtocolStatusTypeDef status = {};
        _wait_for_error(status);
        // Without retransmission the request ends after its one try, freeing its slot: wait for that, so the next
        // frame goes out on its own
        const uint32_t start = bench::cycles();
        while (HAL_FDCAN_GetTxFifoFreeLevel(&_can) < 3 && bench::cycles_to_us(bench::cycles() - start) < FRAME_TIMEOUT_US) {
        }
        const uint32_t nominal = status.LastErrorCode;
        const uint32_t data = status.DataLastErrorCode;
        if (data != FDCAN_PROTOCOL_ERROR_NONE && data != FDCAN_PROTOCOL_ERROR_NO_CHANGE &&
            data != FDCAN_PROTOCOL_ERROR_ACK) {
            outcome.data_errors++;
        }
        if (nominal == FDCAN_PROTOCOL_ERROR_ACK || data == FDCAN_PROTOCOL_ERROR_ACK) {
            outcome.reached_ack++;
        } else if (_is_bit_error(nominal) || _is_bit_error(data)) {
            outcome.bit_errors++;
        } else {
            outcome.other++;
            bench::info("%s frame %d: last error code %lu, data phase %lu", kind.name, n,
                        (unsigned long)status.LastErrorCode, (unsigned long)status.DataLastErrorCode);
        }
    }
    return outcome;
}

void _test_reaches_ack(const Kind& kind) {
    TEST_ASSERT_EQUAL_PTR_MESSAGE(FDCAN1, _can.Instance, "FDCAN didn't start");
    digitalWrite(CAN_STANDBY_PIN, LOW);
    delayMicroseconds(STANDBY_SETTLE_US);
    const Outcome outcome = _send(kind);
    char name[40];
    snprintf(name, sizeof(name), "%s_round_trips", kind.name);
    bench::metric(name, outcome.reached_ack, "count");
    snprintf(name, sizeof(name), "%s_bit_errors", kind.name);
    bench::metric(name, outcome.bit_errors, "count");
    snprintf(name, sizeof(name), "%s_data_phase_errors", kind.name);
    bench::metric(name, outcome.data_errors, "count");
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, outcome.bit_errors, "bits came back wrong: TX_CAN, RX_CAN or the transceiver");
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, outcome.data_errors, "errors in the 5 Mbps data phase");
    TEST_ASSERT_EQUAL_INT_MESSAGE(FRAMES_PER_KIND, outcome.reached_ack, "frames didn't get round the transceiver");
}

}  // namespace


void test_fdcan_starts() {
    pinMode(CAN_STANDBY_PIN, OUTPUT);
    digitalWrite(CAN_STANDBY_PIN, LOW);

    // PD0/PD1 and FDCAN1 as motor.cpp's _init_fdcan(), but without automatic retransmission, as there
    __HAL_RCC_GPIOD_CLK_ENABLE();
    GPIO_InitTypeDef gpio = {};
    gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF9_FDCAN1;
    HAL_GPIO_Init(GPIOD, &gpio);

    __HAL_RCC_FDCAN_CLK_ENABLE();
    _can.Instance = FDCAN1;
    _can.Init.ClockDivider = FDCAN_CLOCK_DIV1;
    _can.Init.FrameFormat = FDCAN_FRAME_FD_BRS;
    _can.Init.Mode = FDCAN_MODE_NORMAL;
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
    TEST_ASSERT_EQUAL(HAL_OK, HAL_FDCAN_ConfigGlobalFilter(&_can, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE,
                                                           FDCAN_REJECT_REMOTE));
    TEST_ASSERT_EQUAL(HAL_OK, HAL_FDCAN_ConfigTxDelayCompensation(&_can, DATA_PRESCALER * TIME_SEG1, 0));
    TEST_ASSERT_EQUAL(HAL_OK, HAL_FDCAN_EnableTxDelayCompensation(&_can));
    TEST_ASSERT_EQUAL_MESSAGE(HAL_OK, HAL_FDCAN_Start(&_can), "HAL_FDCAN_Start failed");
}


void test_classic_frames_round_trip() { _test_reaches_ack(CLASSIC); }
void test_fd_frames_round_trip() { _test_reaches_ack(FD); }
void test_fd_brs_frames_round_trip() { _test_reaches_ack(FD_BRS); }


void test_standby_stops_the_transceiver() {
    TEST_ASSERT_EQUAL_PTR_MESSAGE(FDCAN1, _can.Instance, "FDCAN didn't start");
    digitalWrite(CAN_STANDBY_PIN, HIGH);
    delayMicroseconds(STANDBY_SETTLE_US);
    const Outcome outcome = _send(CLASSIC);
    digitalWrite(CAN_STANDBY_PIN, LOW);
    bench::metric("standby_bit_errors", outcome.bit_errors, "count");
    bench::metric("standby_round_trips", outcome.reached_ack, "count");
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, outcome.reached_ack, "frames still went round in standby: is CAN Standby (PD3) "
                                                          "connected to the transceiver's STBY?");
    TEST_ASSERT_EQUAL_INT(FRAMES_PER_KIND, outcome.bit_errors);
}


void test_not_bus_off() {
    FDCAN_ProtocolStatusTypeDef status = {};
    FDCAN_ErrorCountersTypeDef counters = {};
    HAL_FDCAN_GetProtocolStatus(&_can, &status);
    HAL_FDCAN_GetErrorCounters(&_can, &counters);
    bench::metric("tx_error_count", counters.TxErrorCnt, "count");
    bench::metric("bus_off", status.BusOff, "bit");
    HAL_FDCAN_Stop(&_can);
    HAL_FDCAN_DeInit(&_can);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, status.BusOff, "went bus-off: errors other than the expected ones");
}


void setup() {
    bench::begin("test_13_can_transceiver");
    UNITY_BEGIN();
    RUN_TEST(test_fdcan_starts);
    RUN_TEST(test_classic_frames_round_trip);
    RUN_TEST(test_fd_frames_round_trip);
    RUN_TEST(test_fd_brs_frames_round_trip);
    RUN_TEST(test_standby_stops_the_transceiver);
    RUN_TEST(test_not_bus_off);
    UNITY_END();
    bench::end();
}


void loop() {}
