// test_13_can_transceiver
// Tier 1 (the MCU board on the main board): FDCAN1 through the main board's CAN transceiver
// (U8, ATA6563) onto the bus, at motor.cpp's 1 Mbps / 5 Mbps timing, with nothing on the CAN-FD port. Tier 0's
// test_06_fdcan checked the controller alone; this checks PD0/PD1, the transceiver, its standby pin (PD3) and the bus
// around it (R28, R32 split termination).
//
// With no other node on the bus, nothing acknowledges a frame, so every frame ends in an acknowledge error. That's the
// point: the controller reads every bit it sends back through the transceiver (RXD), so a frame that gets as far as
// the acknowledge slot went out onto CANH/CANL and back intact, including the 5 Mbps data phase of a bit-rate-switched
// frame. A broken path shows up earlier, as a bit error: the controller sent a dominant bit and read back recessive.
// The controller logs a bit-rate-switched frame's acknowledge error in its data phase error code, not the nominal one,
// so an acknowledge error in either counts as reaching the acknowledge slot.
// - Transceiver on (standby low): every frame reaches the acknowledge slot, with no data phase error
// - Transceiver in standby (high): it stops driving the bus, so every frame fails with a bit error. Each standby frame
//   is traced: its error codes and their timing, the error counter, and the pins themselves (TXD, RXD and the standby
//   pin, sampled through GPIOD's input register, which reads a pin even while FDCAN1 drives it), standing in for a
//   scope. Then the same again with a gap between frames, only recorded: if spacing the frames out changes the
//   result, the difference is the controller's timing, not the board
// Frames go out once each (no automatic retransmission). The transmit error counter climbs by 8 per frame, which
// FRAMES_PER_KIND keeps short of bus-off.
//
// Needs: the main board only, nothing plugged into the main board's ports.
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

constexpr int FRAMES_PER_KIND = 5;          // 5 runs of 5 frames, 8 each on the transmit error counter: 200 of 256
constexpr uint32_t FRAME_TIMEOUT_US = 2000;
constexpr uint32_t STANDBY_SETTLE_US = 100;  // the ATA6563's mode change takes tens of microseconds
constexpr uint32_t STANDBY_GAP_US = 1000;   // between frames in the standby test's spaced-out run
// How long each frame's pins are sampled from when it's queued, at least: a frame that fails at its start of frame
// (as in standby) only drives TXD low for that one bit, 1 us, and is over (with its passive error flag, delimiter,
// intermission and suspend) in about 25 us. It also keeps the next frame from being queued before then: queued during
// that error sequence, every other standby frame logged no error at all (test runs of 10 December 2026)
constexpr uint32_t PIN_WINDOW_US = 50;

// The CAN pins' bits in GPIOD's registers (pins.h)
constexpr uint32_t RXD_BIT = 0;      // PD0, CAN_RX_PIN
constexpr uint32_t TXD_BIT = 1;      // PD1, CAN_TX_PIN
constexpr uint32_t STANDBY_BIT = 3;  // PD3, CAN_STANDBY_PIN

// The protocol status register's ACT field
const char* const ACTIVITY_NAMES[] = {"synchronizing", "idle", "receiving", "transmitting"};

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
    int frames_on_txd = 0;     // frames whose attempt showed on TXD (it went low)
    uint32_t rxd_low = 0;      // samples with RXD low, over every frame
    uint32_t standby_low = 0;  // samples with the standby pin low, over every frame
};

// What one frame did, from the controller's registers and from the pins
struct Trace {
    uint32_t nominal = FDCAN_PROTOCOL_ERROR_NO_CHANGE;  // the first error codes logged
    uint32_t data = FDCAN_PROTOCOL_ERROR_NO_CHANGE;
    float error_us = -1.0f;  // from queueing the frame to its first error code, -1 if none in FRAME_TIMEOUT_US
    uint32_t later_nominal = FDCAN_PROTOCOL_ERROR_NO_CHANGE;  // error codes logged after those, until the slot freed
    uint32_t later_data = FDCAN_PROTOCOL_ERROR_NO_CHANGE;
    bool freed = false;     // the frame's FIFO slot came free (its one try ended) within FRAME_TIMEOUT_US
    uint32_t tec = 0;       // the transmit error counter afterwards
    uint32_t passive = 0;   // error passive afterwards
    uint32_t activity = 0;  // what the controller was doing afterwards (ACTIVITY_NAMES)
    uint32_t samples = 0;   // pin samples, from queueing the frame until its slot freed
    uint32_t txd_low = 0;
    uint32_t rxd_low = 0;
    uint32_t standby_low = 0;
    float sample_us = 0.0f;  // the time between samples
};

// The last error codes, read once (reading the protocol status register resets them to "no change")
void _clear_errors() {
    FDCAN_ProtocolStatusTypeDef status = {};
    HAL_FDCAN_GetProtocolStatus(&_can, &status);
}

void _sample_pins(Trace& trace) {
    const uint32_t pins = GPIOD->IDR;
    trace.samples++;
    trace.txd_low += (pins & (1UL << TXD_BIT)) ? 0 : 1;
    trace.rxd_low += (pins & (1UL << RXD_BIT)) ? 0 : 1;
    trace.standby_low += (pins & (1UL << STANDBY_BIT)) ? 0 : 1;
}

// Wait for the frame just queued to fail, sampling the pins throughout, for PIN_WINDOW_US at least. First its error
// code: each read of the protocol status resets both last error codes to "no change", so the read that shows one is
// the one kept, and the register isn't read again until the slot frees. (Waiting for the transmit FIFO to empty
// instead reads too early: its free level can lag the frame just queued.) The register is read directly, not through
// the HAL, so the pins are sampled every fraction of a bit. Then its FIFO slot: without retransmission the request
// ends after its one try, so the next frame goes out on its own
Trace _follow_frame() {
    Trace trace;
    const uint32_t timeout = SystemCoreClock / 1000000 * FRAME_TIMEOUT_US;
    const uint32_t window = SystemCoreClock / 1000000 * PIN_WINDOW_US;
    const uint32_t start = bench::cycles();
    bool seen = false;
    uint32_t now = start;
    do {
        _sample_pins(trace);
        if (!seen) {
            const uint32_t psr = _can.Instance->PSR;
            const uint32_t nominal = psr & FDCAN_PSR_LEC;
            const uint32_t data = (psr & FDCAN_PSR_DLEC) >> FDCAN_PSR_DLEC_Pos;
            if (nominal != FDCAN_PROTOCOL_ERROR_NO_CHANGE || data != FDCAN_PROTOCOL_ERROR_NO_CHANGE) {
                trace.nominal = nominal;
                trace.data = data;
                trace.error_us = bench::cycles_to_us(bench::cycles() - start);
                seen = true;
            }
        }
        now = bench::cycles();
    } while (now - start < window || (!seen && now - start < timeout));
    FDCAN_ProtocolStatusTypeDef status = {};

    const uint32_t freeing = bench::cycles();
    while (HAL_FDCAN_GetTxFifoFreeLevel(&_can) < 3 && bench::cycles() - freeing < timeout) {
        _sample_pins(trace);
    }
    trace.freed = HAL_FDCAN_GetTxFifoFreeLevel(&_can) == 3;
    trace.sample_us = bench::cycles_to_us(bench::cycles() - start) / trace.samples;

    HAL_FDCAN_GetProtocolStatus(&_can, &status);
    trace.later_nominal = status.LastErrorCode;
    trace.later_data = status.DataLastErrorCode;
    trace.activity = status.Activity;
    trace.passive = status.ErrorPassive;
    FDCAN_ErrorCountersTypeDef counters = {};
    HAL_FDCAN_GetErrorCounters(&_can, &counters);
    trace.tec = counters.TxErrorCnt;
    return trace;
}

void _print_trace(const char* label, int n, const Trace& trace) {
    bench::info("%s frame %d: first error %lu/%lu after %.1f us, later %lu/%lu; slot %s; TEC %lu%s; %s", label, n,
                (unsigned long)trace.nominal, (unsigned long)trace.data, trace.error_us,
                (unsigned long)trace.later_nominal, (unsigned long)trace.later_data,
                trace.freed ? "freed" : "STILL PENDING", (unsigned long)trace.tec, trace.passive ? " (passive)" : "",
                ACTIVITY_NAMES[trace.activity & 3]);
    bench::info("%s frame %d: samples low: TXD %lu, RXD %lu, standby pin %lu, of %lu (one every %.2f us)", label, n,
                (unsigned long)trace.txd_low, (unsigned long)trace.rxd_low, (unsigned long)trace.standby_low,
                (unsigned long)trace.samples, trace.sample_us);
}

bool _is_bit_error(uint32_t code) {
    return code == FDCAN_PROTOCOL_ERROR_BIT0 || code == FDCAN_PROTOCOL_ERROR_BIT1;
}

// Send FRAMES_PER_KIND frames of a kind, gap_us apart, and tally how each ended. With label, print each frame's trace
// once they've all gone, so printing doesn't space them out
Outcome _send(const Kind& kind, const char* label = nullptr, uint32_t gap_us = 0) {
    Outcome outcome;
    Trace traces[FRAMES_PER_KIND];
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
        const Trace trace = _follow_frame();
        traces[n] = trace;
        outcome.frames_on_txd += trace.txd_low > 0 ? 1 : 0;
        outcome.rxd_low += trace.rxd_low;
        outcome.standby_low += trace.standby_low;
        const uint32_t nominal = trace.nominal;
        const uint32_t data = trace.data;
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
            if (!label) {
                bench::info("%s frame %d: last error code %lu, data phase %lu", kind.name, n, (unsigned long)nominal,
                            (unsigned long)data);
            }
        }
        if (gap_us) {
            delayMicroseconds(gap_us);
        }
    }
    for (int n = 0; label && n < FRAMES_PER_KIND; n++) {
        _print_trace(label, n, traces[n]);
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


void _standby_metrics(const char* prefix, const Outcome& outcome) {
    char name[48];
    const struct {
        const char* what;
        double value;
    } values[] = {{"bit_errors", static_cast<double>(outcome.bit_errors)},
                  {"round_trips", static_cast<double>(outcome.reached_ack)},
                  {"no_error_frames", static_cast<double>(outcome.other)},
                  {"frames_on_txd", static_cast<double>(outcome.frames_on_txd)},
                  {"rxd_low_samples", static_cast<double>(outcome.rxd_low)},
                  {"pin_low_samples", static_cast<double>(outcome.standby_low)}};
    for (const auto& value : values) {
        snprintf(name, sizeof(name), "%s_%s", prefix, value.what);
        bench::metric(name, value.value, "count");
    }
}


void test_standby_stops_the_transceiver() {
    TEST_ASSERT_EQUAL_PTR_MESSAGE(FDCAN1, _can.Instance, "FDCAN didn't start");
    digitalWrite(CAN_STANDBY_PIN, HIGH);
    delayMicroseconds(STANDBY_SETTLE_US);
    const Outcome outcome = _send(CLASSIC, "standby");
    const Outcome spaced = _send(CLASSIC, "standby_spaced", STANDBY_GAP_US);
    digitalWrite(CAN_STANDBY_PIN, LOW);
    _standby_metrics("standby", outcome);
    _standby_metrics("standby_spaced", spaced);
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, outcome.reached_ack + spaced.reached_ack,
                                  "frames still went round in standby: is CAN Standby (PD3) connected to the "
                                  "transceiver's STBY?");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, outcome.standby_low + spaced.standby_low,
                                     "the standby pin (PD3) read low while driven high: shorted or held low");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, outcome.rxd_low + spaced.rxd_low,
                                     "RXD (PD0) went low in standby: the transceiver passed bus activity through or "
                                     "flagged a wake-up");
    TEST_ASSERT_EQUAL_INT_MESSAGE(FRAMES_PER_KIND, outcome.frames_on_txd, "a standby frame never showed on TXD (PD1)");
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
