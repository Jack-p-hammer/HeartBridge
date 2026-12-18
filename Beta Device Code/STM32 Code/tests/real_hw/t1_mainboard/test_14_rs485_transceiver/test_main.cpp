// test_14_rs485_transceiver
// Tier 1 (the MCU board on the main board): the screens' RS485 link from USART2 through the main board's transceiver
// (U7, THVD1439) to the bus (RS485_A, RS485_B), with nothing on the RS485 ports. Each step narrows down
// where a frame stops:
// - USART2 set up as screens.cpp does it (screens::init(), which pings for BOOT_TIMEOUT_MS and gives up, as no screen
//   answers): the UART on, hardware DE on and active high, PD4, PD5 and PD6 on USART2 (AF7)
// - one frame from screens.cpp, traced on the pins through GPIOD's input register (which reads a pin even while
//   USART2 drives it), standing in for a scope: TX (PD5) carries bits about 8.7 us long (115200 baud), DE (PD4) goes
//   high around the frame, and no TX bit goes out while DE is low. U7's DE and /RE are tied, so U7 can't read its own
//   frame back: the MCU side is all the board can check by itself
// - U7 driving the bus, with PD4 and PD5 as plain GPIO and the operator reading A - B on a multimeter: about +2 to
//   +3.3 V with D high, the same negative with D low, near 0 V with the driver off (DE low) and D high. That last
//   one also catches U7 placed 180 degrees round, which leaves A following D and B near 0.4 V
//
// Needs: the main board only, nothing plugged into the main board's ports. A multimeter on the RS485_A test point
// (red) and the RS485_B test point (black) for the last test.
#include <Arduino.h>
#include <unity.h>

#include "bench.h"
#include "pins.h"
#include "screens.h"

namespace {

constexpr uint32_t PROMPT_TIMEOUT_MS = 120000;
constexpr uint32_t FRAME_WAIT_MS = 2000;  // longer than screens.cpp's 500 ms reply timeout, after which it resends
constexpr uint32_t FRAME_END_US = 2000;   // DE low this long after it was last high: the frame is over
constexpr uint32_t SETTLE_MS = 5;         // U7's driver enable and output change take microseconds

// The RS485 pins' bits in GPIOD's registers (pins.h)
constexpr uint32_t DE_BIT = 4;  // PD4, SCREEN_DE_PIN
constexpr uint32_t TX_BIT = 5;  // PD5, SCREEN_TX_PIN
constexpr uint32_t RX_BIT = 6;  // PD6, SCREEN_RX_PIN
constexpr uint32_t MODER_AF = 2;
constexpr uint32_t AF_USART2 = 7;

// What one frame did on the pins
struct Trace {
    uint32_t samples = 0;
    uint32_t de_high = 0;        // samples with DE high
    uint32_t tx_low = 0;         // samples with TX low (a 0 bit or a start bit)
    uint32_t tx_undriven = 0;    // samples with TX low while DE was low: a bit U7 didn't put on the bus
    float de_high_us = 0.0f;     // from DE's first rise to its last fall
    float shortest_low_us = 0.0f;  // the shortest run of TX low: one bit, if the frame has a lone 0 bit
};

bool _ask(const char* id, const char* question) {
    bool answer = false;
    if (!bench::prompt_yes_no(id, question, PROMPT_TIMEOUT_MS, answer)) {
        pinMode(SCREEN_DE_PIN, INPUT);  // R19 holds U7 in receive
        TEST_IGNORE_MESSAGE("nobody answered (run it with run_bench.py)");
    }
    return answer;
}

// Run screens.cpp until a frame has gone out, sampling the pins throughout. Interrupts stay on (USART2 sends from
// its interrupt), so a run measured across one can come out a microsecond or two short
Trace _trace_frame() {
    Trace trace;
    const uint32_t wait = SystemCoreClock / 1000 * FRAME_WAIT_MS;
    const uint32_t end = SystemCoreClock / 1000000 * FRAME_END_US;
    const uint32_t start = bench::cycles();
    uint32_t first_de = 0;
    uint32_t last_de = 0;
    uint32_t low_since = 0;
    uint32_t shortest_low = UINT32_MAX;
    bool was_low = false;
    for (uint32_t now = start; now - start < wait; now = bench::cycles()) {
        screens::update();
        const uint32_t pins = GPIOD->IDR;
        const bool de = pins & (1UL << DE_BIT);
        const bool tx_low = !(pins & (1UL << TX_BIT));
        trace.samples++;
        if (de) {
            first_de = trace.de_high == 0 ? now : first_de;
            last_de = now;
            trace.de_high++;
        }
        trace.tx_low += tx_low ? 1 : 0;
        trace.tx_undriven += (tx_low && !de) ? 1 : 0;
        if (tx_low && !was_low) {
            low_since = now;
        } else if (!tx_low && was_low && now - low_since < shortest_low) {
            shortest_low = now - low_since;
        }
        was_low = tx_low;
        if (trace.de_high > 0 && now - last_de > end) {
            break;
        }
    }
    trace.de_high_us = bench::cycles_to_us(last_de - first_de);
    trace.shortest_low_us = shortest_low == UINT32_MAX ? 0.0f : bench::cycles_to_us(shortest_low);
    return trace;
}

}  // namespace


// screens.cpp's own setup, then its registers: what the firmware asked for is what USART2 and GPIOD hold
void test_usart2_set_up() {
    const ErrorCode error = screens::init();
    bench::info("screens::init() returned %s (no screens plugged in: expected not to answer)", error_name(error));
    const uint32_t cr1 = USART2->CR1;
    const uint32_t cr3 = USART2->CR3;
    const uint32_t moder = GPIOD->MODER;
    const uint32_t afrl = GPIOD->AFR[0];
    bench::info("USART2 CR1 0x%08lX CR3 0x%08lX BRR %lu; GPIOD MODER 0x%08lX AFRL 0x%08lX", (unsigned long)cr1,
                (unsigned long)cr3, (unsigned long)USART2->BRR, (unsigned long)moder, (unsigned long)afrl);
    int pins_on_usart2 = 0;
    for (uint32_t bit : {DE_BIT, TX_BIT, RX_BIT}) {
        const bool af = ((moder >> (2 * bit)) & 3) == MODER_AF;
        const bool usart2 = ((afrl >> (4 * bit)) & 0xF) == AF_USART2;
        pins_on_usart2 += (af && usart2) ? 1 : 0;
    }
    bench::metric("usart2_on", (cr1 & USART_CR1_UE) && (cr1 & USART_CR1_TE) ? 1 : 0, "bit");
    bench::metric("hardware_de_on", (cr3 & USART_CR3_DEM) && !(cr3 & USART_CR3_DEP) ? 1 : 0, "bit");
    bench::metric("pins_on_usart2", pins_on_usart2, "count");
    TEST_ASSERT_TRUE_MESSAGE(cr1 & USART_CR1_UE, "USART2 is off");
    TEST_ASSERT_TRUE_MESSAGE(cr1 & USART_CR1_TE, "USART2's transmitter is off");
    TEST_ASSERT_TRUE_MESSAGE(cr3 & USART_CR3_DEM, "USART2's hardware DE is off: PD4 never goes high");
    TEST_ASSERT_FALSE_MESSAGE(cr3 & USART_CR3_DEP, "USART2's DE is active low: U7 would listen while sending");
    TEST_ASSERT_EQUAL_INT_MESSAGE(3, pins_on_usart2, "PD4, PD5 or PD6 isn't on USART2 (AF7)");
}


// One of screens.cpp's frames, on the pins as the main board sees them
void test_frame_on_pins() {
    const ErrorCode queued = screens::send_to_all(screens::CommandKind::PING, "PING");
    TEST_ASSERT_EQUAL_MESSAGE(ErrorCode::NORMAL_OPERATION, queued, "couldn't queue a PING");
    const Trace trace = _trace_frame();
    bench::info("%lu samples: DE high %lu, TX low %lu, TX low with DE low %lu", (unsigned long)trace.samples,
                (unsigned long)trace.de_high, (unsigned long)trace.tx_low, (unsigned long)trace.tx_undriven);
    bench::metric("de_high_us", trace.de_high_us, "us");
    bench::metric("tx_bit_us", trace.shortest_low_us, "us");
    bench::metric("tx_bits_undriven", trace.tx_undriven, "count");
    TEST_ASSERT_TRUE_MESSAGE(trace.tx_low > 0, "nothing on TX (PD5): USART2 sent nothing, or PD5 is held high");
    TEST_ASSERT_TRUE_MESSAGE(trace.de_high > 0, "DE (PD4) never went high: hardware DE isn't reaching the pin, or "
                                                "it's held low (R19 shorted, U7 pins 2-3 shorted to ground?)");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, trace.tx_undriven, "TX bits went out while DE was low: U7 dropped them");
}


// U7 driving the bus, from GPIO, so whatever this shows is the board's and not USART2's
void test_driver_drives_bus() {
    USART2->CR1 &= ~USART_CR1_UE;  // nothing else drives the pins from here on
    pinMode(SCREEN_TX_PIN, OUTPUT);
    pinMode(SCREEN_DE_PIN, OUTPUT);
    digitalWrite(SCREEN_TX_PIN, HIGH);
    digitalWrite(SCREEN_DE_PIN, HIGH);
    delay(SETTLE_MS);
    const bool high = _ask("bus_d_high", "U7's driver is on with D high. Red probe on the RS485_A test point, "
                                         "black on RS485_B: does the multimeter read +1.5 V or more?");
    digitalWrite(SCREEN_TX_PIN, LOW);
    delay(SETTLE_MS);
    const bool low = _ask("bus_d_low", "Now D is low: does it read -1.5 V or less?");
    // Driver off with D back high: a U7 placed 180 degrees round sits with its /RE pull-up on RS485_A and its supply
    // on USART_TX, so A still follows D here, where a correctly placed one has let go of the bus
    digitalWrite(SCREEN_TX_PIN, HIGH);
    digitalWrite(SCREEN_DE_PIN, LOW);
    delay(SETTLE_MS);
    const bool off = _ask("bus_off", "Now the driver is off (DE low), D high again: has it dropped to near 0 V, well "
                                     "under 1.5 V either way?");
    pinMode(SCREEN_DE_PIN, INPUT);  // R19 holds U7 in receive
    pinMode(SCREEN_TX_PIN, INPUT);
    bench::metric("bus_driven_ok", (high ? 1 : 0) + (low ? 1 : 0) + (off ? 1 : 0), "count");
    TEST_ASSERT_TRUE_MESSAGE(high || low, "U7 isn't driving A/B at all: check its +3.3 V supply (pin 8), its solder "
                                          "joints, and A/B for shorts");
    TEST_ASSERT_TRUE_MESSAGE(low, "the bus didn't reverse with D low: U7's D (pin 4) isn't following USART_TX (an open "
                                  "between PD5 and pin 4 leaves D high), or one of A/B isn't driven");
    TEST_ASSERT_TRUE_MESSAGE(high, "the bus didn't go positive with D high: one of A/B isn't driven, or A and B are "
                                   "swapped");
    TEST_ASSERT_TRUE_MESSAGE(off, "A/B stays driven with DE low: U7 placed 180 degrees round (A follows D, B sits "
                                  "near 0.4 V), DE stuck high, or something else drives the bus");
}


void setup() {
    bench::begin("test_14_rs485_transceiver");
    UNITY_BEGIN();
    RUN_TEST(test_usart2_set_up);
    RUN_TEST(test_frame_on_pins);
    RUN_TEST(test_driver_drives_bus);
    UNITY_END();
    bench::end();
}


void loop() {}
