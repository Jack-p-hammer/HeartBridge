// bench.cpp
// See bench.h. The fault handlers are in this file on purpose: the library is linked as an archive, and the linker
// only uses an archive's definition of HardFault_Handler (over the core's weak one) when it pulls
// in the object for another reason. Every test calls bench::begin(), which pulls in this one.
#include "bench.h"
#include "bench_error.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "stm32g4xx_ll_tim.h"

namespace bench {
namespace {

// --- RTC backup registers: 32 words that survive a reset but not a power cycle (no battery on VBAT) ---
// 0 to KEEP_WORDS - 1 are the tests' (keep_read()), the rest hold the fault record below
constexpr int BACKUP_WORDS = 32;
constexpr int FAULT_MAGIC_WORD = 16;
constexpr int FAULT_KIND_WORD = 17;
constexpr int FAULT_PC_WORD = 18;      // HardFault: the faulting instruction. HAL error: unused
constexpr int FAULT_LR_WORD = 19;      // HardFault: its return address. HAL error: the line
constexpr int FAULT_PSR_WORD = 20;
constexpr int FAULT_CFSR_WORD = 21;    // Configurable Fault Status Register: why (bus, memory or usage fault)
constexpr int FAULT_HFSR_WORD = 22;    // HardFault Status Register
constexpr int FAULT_BFAR_WORD = 23;    // bus fault address, valid when CFSR's BFARVALID is set
constexpr int FAULT_MMFAR_WORD = 24;   // memory fault address, valid when CFSR's MMARVALID is set
constexpr int FAULT_COUNT_WORD = 25;   // faults in a row without a test finishing, see _fault_finish()
constexpr int FAULT_FILE_WORD = 26;    // HAL error: the end of the source file's name, 4 words
constexpr int FAULT_FILE_WORDS = 4;
constexpr uint32_t FAULT_MAGIC = 0xBE7C0F17;
constexpr uint32_t FAULT_COUNT_MAGIC = 0xC0DE0000;  // in the top half of FAULT_COUNT_WORD, the count in the bottom
constexpr uint32_t KIND_HARDFAULT = 1;
constexpr uint32_t KIND_HAL_ERROR = 2;
// After this many faults in a row, stop resetting and repeat the report instead, so a test that faults on every boot
// (or a clock that never starts) doesn't reset forever
constexpr uint32_t MAX_FAULTS_IN_A_ROW = 3;

constexpr uint32_t READY_PERIOD_MS = 500;  // BENCH,READY repeats this often while begin() waits

const char* _test_name = "unknown";
bool _console_started = false;
LastFault _last_fault;
char _uid[25] = "";
char _reset_flags[48] = "";
uint32_t _reset_flags_raw = 0;


// Backup register access needs the PWR and RTC APB clocks, and the backup domain's write protection off
void _backup_unlock() {
    RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN | RCC_APB1ENR1_RTCAPBEN;
    (void)RCC->APB1ENR1;  // read back so the clocks are on before the next access
    PWR->CR1 |= PWR_CR1_DBP;
}

volatile uint32_t* _backup() {
    return &TAMP->BKP0R;
}

uint32_t _backup_read(int index) {
    _backup_unlock();
    return _backup()[index];
}

void _backup_write(int index, uint32_t value) {
    _backup_unlock();
    _backup()[index] = value;
}


// --- Raw console: USART1 by register, for the fault handlers, which can't use Serial (interrupt-driven, and maybe
// not started yet). Same pins and baud as Serial (PA9 TX, AF7), from whatever the clocks are at the time ---
void _raw_begin() {
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN;
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
    (void)RCC->APB2ENR;
    RCC->CCIPR &= ~RCC_CCIPR_USART1SEL;  // clock USART1 from PCLK2, which the baud rate below is worked out from
    GPIOA->MODER = (GPIOA->MODER & ~(3UL << (9 * 2))) | (2UL << (9 * 2));            // PA9 alternate function
    GPIOA->AFR[1] = (GPIOA->AFR[1] & ~(0xFUL << ((9 - 8) * 4))) | (7UL << ((9 - 8) * 4));  // AF7, USART1_TX
    SystemCoreClockUpdate();
    USART1->CR1 = 0;
    USART1->PRESC = 0;
    USART1->BRR = (HAL_RCC_GetPCLK2Freq() + CONSOLE_BAUD / 2) / CONSOLE_BAUD;
    USART1->CR1 = USART_CR1_TE | USART_CR1_UE;
}

void _raw_char(char c) {
    while (!(USART1->ISR & USART_ISR_TXE)) {
    }
    USART1->TDR = static_cast<uint8_t>(c);
}

void _raw_str(const char* s) {
    while (s && *s) {
        _raw_char(*s++);
    }
}

void _raw_hex(const char* label, uint32_t value) {
    static const char DIGITS[] = "0123456789ABCDEF";
    _raw_str(label);
    _raw_str("0x");
    for (int shift = 28; shift >= 0; shift -= 4) {
        _raw_char(DIGITS[(value >> shift) & 0xF]);
    }
}

void _raw_dec(uint32_t value) {
    char digits[11];
    int n = 0;
    do {
        digits[n++] = static_cast<char>('0' + value % 10);
        value /= 10;
    } while (value && n < 10);
    while (n) {
        _raw_char(digits[--n]);
    }
}

void _raw_end_line() {
    _raw_str("\r\n");
    while (!(USART1->ISR & USART_ISR_TC)) {
    }
}

// Busy-wait about ms milliseconds without SysTick, which can't run inside a fault handler
void _raw_delay_ms(uint32_t ms) {
    const uint32_t loops_per_ms = SystemCoreClock / 4000;  // about 4 cycles per loop pass
    for (volatile uint32_t i = 0; i < ms * loops_per_ms; i++) {
    }
}

// The MCU board's red LED (PB1, high = on), by register
void _fault_led(bool on) {
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOBEN;
    (void)RCC->AHB2ENR;
    GPIOB->MODER = (GPIOB->MODER & ~(3UL << (1 * 2))) | (1UL << (1 * 2));
    GPIOB->BSRR = on ? GPIO_BSRR_BS1 : GPIO_BSRR_BR1;
}

uint32_t _faults_in_a_row() {
    const uint32_t word = _backup_read(FAULT_COUNT_WORD);
    return (word & 0xFFFF0000) == FAULT_COUNT_MAGIC ? (word & 0xFFFF) : 0;
}

// After a fault's report: reset, unless the board has faulted MAX_FAULTS_IN_A_ROW times without a test finishing.
// Then repeat print_report every second with the red LED blinking, until a power cycle
__attribute__((noreturn)) void _fault_finish(void (*print_report)()) {
    const uint32_t count = _faults_in_a_row() + 1;
    _backup_write(FAULT_COUNT_WORD, FAULT_COUNT_MAGIC | (count & 0xFFFF));
    if (count < MAX_FAULTS_IN_A_ROW) {
        _raw_delay_ms(50);  // let run_bench.py read the line before the board resets
        NVIC_SystemReset();
    }
    for (bool led = true;; led = !led) {
        _fault_led(led);
        print_report();
        _raw_delay_ms(1000);
    }
}

// HardFault report, from the registers the CPU stacked (frame) and the fault status registers
uint32_t _frame_pc = 0;
uint32_t _frame_lr = 0;
uint32_t _frame_psr = 0;

void _print_hard_fault() {
    _raw_str("BENCH,FAULT,");
    _raw_str(_test_name);
    _raw_hex(",pc=", _frame_pc);
    _raw_hex(",lr=", _frame_lr);
    _raw_hex(",psr=", _frame_psr);
    _raw_hex(",cfsr=", SCB->CFSR);
    _raw_hex(",hfsr=", SCB->HFSR);
    _raw_hex(",bfar=", SCB->BFAR);
    _raw_hex(",mmfar=", SCB->MMFAR);
    _raw_end_line();
}

const char* _hal_error_file = "";
int _hal_error_line = 0;

void _print_hal_error() {
    _raw_str("BENCH,HAL_ERROR,");
    _raw_str(_test_name);
    _raw_char(',');
    _raw_str(_hal_error_file);
    _raw_char(',');
    _raw_dec(static_cast<uint32_t>(_hal_error_line));
    _raw_end_line();
}

// The last FAULT_FILE_WORDS * 4 characters of path's file name, for the fault record
const char* _file_tail(const char* path) {
    const char* name = path ? path : "";
    for (const char* p = name; *p; p++) {
        if (*p == '/' || *p == '\\') {
            name = p + 1;
        }
    }
    const size_t length = strlen(name);
    const size_t keep = FAULT_FILE_WORDS * 4;
    return length > keep ? name + (length - keep) : name;
}

// Print the previous boot's fault record, if there is one, then clear it (the count stays, see _fault_finish())
void _report_last_fault() {
    if (_backup_read(FAULT_MAGIC_WORD) != FAULT_MAGIC) {
        return;
    }
    _last_fault.present = true;
    _last_fault.hard_fault = _backup_read(FAULT_KIND_WORD) == KIND_HARDFAULT;
    _last_fault.pc = _backup_read(FAULT_PC_WORD);
    _last_fault.lr = _backup_read(FAULT_LR_WORD);
    _last_fault.psr = _backup_read(FAULT_PSR_WORD);
    _last_fault.cfsr = _backup_read(FAULT_CFSR_WORD);
    _last_fault.hfsr = _backup_read(FAULT_HFSR_WORD);
    _last_fault.bfar = _backup_read(FAULT_BFAR_WORD);
    _last_fault.mmfar = _backup_read(FAULT_MMFAR_WORD);
    _last_fault.line = _last_fault.hard_fault ? 0 : _last_fault.lr;
    for (int i = 0; i < FAULT_FILE_WORDS && !_last_fault.hard_fault; i++) {
        const uint32_t word = _backup_read(FAULT_FILE_WORD + i);
        memcpy(&_last_fault.file[i * 4], &word, 4);
    }

    char line[200];
    if (_last_fault.hard_fault) {
        snprintf(line, sizeof(line),
                 "BENCH,LASTFAULT,%s,HARDFAULT,pc=0x%08lX,lr=0x%08lX,psr=0x%08lX,cfsr=0x%08lX,hfsr=0x%08lX,"
                 "bfar=0x%08lX,mmfar=0x%08lX",
                 _test_name, (unsigned long)_backup_read(FAULT_PC_WORD), (unsigned long)_backup_read(FAULT_LR_WORD),
                 (unsigned long)_backup_read(FAULT_PSR_WORD), (unsigned long)_backup_read(FAULT_CFSR_WORD),
                 (unsigned long)_backup_read(FAULT_HFSR_WORD), (unsigned long)_backup_read(FAULT_BFAR_WORD),
                 (unsigned long)_backup_read(FAULT_MMFAR_WORD));
    } else {
        char file[FAULT_FILE_WORDS * 4 + 1] = {};
        for (int i = 0; i < FAULT_FILE_WORDS; i++) {
            const uint32_t word = _backup_read(FAULT_FILE_WORD + i);
            memcpy(&file[i * 4], &word, 4);
        }
        snprintf(line, sizeof(line), "BENCH,LASTFAULT,%s,HAL_ERROR,%s,%lu", _test_name, file,
                 (unsigned long)_backup_read(FAULT_LR_WORD));
    }
    BENCH_SERIAL.print(line);
    BENCH_SERIAL.print("\r\n");
    for (int i = FAULT_MAGIC_WORD; i < FAULT_COUNT_WORD; i++) {
        _backup_write(i, 0);
    }
    for (int i = FAULT_FILE_WORD; i < FAULT_FILE_WORD + FAULT_FILE_WORDS; i++) {
        _backup_write(i, 0);
    }
}

void _read_reset_flags() {
    struct Flag {
        uint32_t mask;
        const char* name;
    };
    static const Flag FLAGS[] = {
        {RCC_CSR_LPWRRSTF, "LPWR"}, {RCC_CSR_WWDGRSTF, "WWDG"}, {RCC_CSR_IWDGRSTF, "IWDG"},
        {RCC_CSR_SFTRSTF, "SOFTWARE"}, {RCC_CSR_BORRSTF, "BOR"}, {RCC_CSR_PINRSTF, "PIN"},
        {RCC_CSR_OBLRSTF, "OPTION_BYTES"},
    };
    _reset_flags_raw = RCC->CSR;
    _reset_flags[0] = '\0';
    for (const Flag& flag : FLAGS) {
        if (_reset_flags_raw & flag.mask) {
            if (_reset_flags[0]) {
                strncat(_reset_flags, "|", sizeof(_reset_flags) - strlen(_reset_flags) - 1);
            }
            strncat(_reset_flags, flag.name, sizeof(_reset_flags) - strlen(_reset_flags) - 1);
        }
    }
    if (!_reset_flags[0]) {
        strncpy(_reset_flags, "NONE", sizeof(_reset_flags) - 1);
    }
    RCC->CSR |= RCC_CSR_RMVF;  // clear them, so the next boot sees only its own reset's flags
}

// Wait up to HOST_WAIT_MS for run_bench.py's start byte, repeating BENCH,READY so it knows the board is up
void _wait_for_host() {
    while (BENCH_SERIAL.available()) {
        BENCH_SERIAL.read();
    }
    const uint32_t start_ms = millis();
    uint32_t last_ready_ms = start_ms - READY_PERIOD_MS;
    while (millis() - start_ms < HOST_WAIT_MS) {
        if (millis() - last_ready_ms >= READY_PERIOD_MS) {
            last_ready_ms = millis();
            BENCH_SERIAL.print("BENCH,READY,");
            BENCH_SERIAL.print(_test_name);
            BENCH_SERIAL.print("\r\n");
        }
        if (BENCH_SERIAL.available() && BENCH_SERIAL.read() == HOST_START_BYTE) {
            return;
        }
    }
}

}  // namespace


void console_begin() {
    if (!_console_started) {
#if defined(PIN_SERIAL_RX) && defined(PIN_SERIAL_TX)
        // The ST-LINK's pins (platformio.ini), set here too because in the USB build the console is Serial1, which
        // otherwise takes the core's default USART1 pins
        BENCH_SERIAL.setRx(PIN_SERIAL_RX);
        BENCH_SERIAL.setTx(PIN_SERIAL_TX);
#endif
        BENCH_SERIAL.begin(CONSOLE_BAUD);
        _console_started = true;
    }
}


void begin(const char* test_name) {
    _test_name = test_name ? test_name : "unknown";
    _read_reset_flags();

    // Cycle counter for cycles()
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    snprintf(_uid, sizeof(_uid), "%08lX%08lX%08lX", (unsigned long)HAL_GetUIDw2(), (unsigned long)HAL_GetUIDw1(),
             (unsigned long)HAL_GetUIDw0());

    console_begin();
    _wait_for_host();

    BENCH_SERIAL.print("BENCH,BOOT,");
    BENCH_SERIAL.print(_test_name);
    BENCH_SERIAL.print(",");
    BENCH_SERIAL.print(_uid);
    BENCH_SERIAL.print(",");
    BENCH_SERIAL.print(_reset_flags);
    BENCH_SERIAL.print("\r\n");
    _report_last_fault();
}


void end() {
    BENCH_SERIAL.print("BENCH,DONE,");
    BENCH_SERIAL.print(_test_name);
    BENCH_SERIAL.print("\r\n");
    BENCH_SERIAL.flush();
    _backup_write(FAULT_COUNT_WORD, 0);  // the test finished, so the faults-in-a-row count starts over
}


void metric(const char* name, double value, const char* unit) {
    char line[160];
    snprintf(line, sizeof(line), "METRIC,%s,%s,%.10g,%s", _test_name, name, value, unit);
    BENCH_SERIAL.print(line);
    BENCH_SERIAL.print("\r\n");
}


void info(const char* format, ...) {
    char message[160];
    va_list args;
    va_start(args, format);
    vsnprintf(message, sizeof(message), format, args);
    va_end(args);
    BENCH_SERIAL.print("INFO,");
    BENCH_SERIAL.print(_test_name);
    BENCH_SERIAL.print(",");
    BENCH_SERIAL.print(message);
    BENCH_SERIAL.print("\r\n");
}


bool prompt_yes_no(const char* id, const char* question, uint32_t timeout_ms, bool& answer) {
    while (BENCH_SERIAL.available()) {
        BENCH_SERIAL.read();
    }
    BENCH_SERIAL.print("PROMPT,");
    BENCH_SERIAL.print(_test_name);
    BENCH_SERIAL.print(",");
    BENCH_SERIAL.print(id);
    BENCH_SERIAL.print(",");
    BENCH_SERIAL.print(question);
    BENCH_SERIAL.print("\r\n");
    const uint32_t start_ms = millis();
    while (millis() - start_ms < timeout_ms) {
        if (!BENCH_SERIAL.available()) {
            continue;
        }
        const int c = BENCH_SERIAL.read();
        if (c == 'y' || c == 'Y' || c == 'n' || c == 'N') {
            answer = (c == 'y' || c == 'Y');
            return true;
        }
    }
    return false;
}


const LastFault& last_fault() {
    return _last_fault;
}


void expect_fault() {
    BENCH_SERIAL.print("BENCH,EXPECT_FAULT,");
    BENCH_SERIAL.print(_test_name);
    BENCH_SERIAL.print("\r\n");
    BENCH_SERIAL.flush();
}


float measure_tim16_input_hz(uint32_t ti1_source, int captures) {
    constexpr uint32_t PERIODS_PER_CAPTURE = 8;   // the input capture prescaler: one capture every 8 rising edges
    constexpr uint32_t TIMEOUT_CYCLES = 170000000 / 20;  // 50 ms at 170 MHz without a capture: the clock isn't there

    // TIM16 is on APB2. Timers run at twice PCLK2 when APB2 is divided down (it isn't, in system_clock.cpp)
    const uint32_t apb2_divided = (RCC->CFGR & RCC_CFGR_PPRE2) != RCC_CFGR_PPRE2_DIV1;
    const float timer_hz = static_cast<float>(HAL_RCC_GetPCLK2Freq()) * (apb2_divided ? 2.0f : 1.0f);

    __HAL_RCC_TIM16_CLK_ENABLE();
    if (ti1_source == LL_TIM_TIM16_TI1_RMP_HSE_32) {
        LL_TIM_EnableHSE32(TIM16);  // the HSE/32 input has its own enable, in TIM16's option register
    }
    TIM16->CR1 = 0;
    TIM16->PSC = 0;
    TIM16->ARR = 0xFFFF;
    TIM16->TISEL = ti1_source;
    // Channel 1 as an input from TI1, capture every 8 events, no filter, rising edge
    TIM16->CCMR1 = TIM_CCMR1_CC1S_0 | TIM_CCMR1_IC1PSC_0 | TIM_CCMR1_IC1PSC_1;
    TIM16->CCER = TIM_CCER_CC1E;
    TIM16->EGR = TIM_EGR_UG;
    TIM16->SR = 0;
    TIM16->CR1 = TIM_CR1_CEN;

    BENCH_SERIAL.flush();  // nothing prints with interrupts off
    __disable_irq();
    uint64_t total_ticks = 0;
    int counted = 0;
    uint16_t previous = 0;
    bool have_previous = false;
    uint32_t waited_from = DWT->CYCCNT;
    while (counted < captures) {
        if (DWT->CYCCNT - waited_from > TIMEOUT_CYCLES) {
            break;
        }
        const uint32_t status = TIM16->SR;
        if (!(status & TIM_SR_CC1IF)) {
            continue;
        }
        const uint16_t now = static_cast<uint16_t>(TIM16->CCR1);  // reading CCR1 clears CC1IF
        if (status & TIM_SR_CC1OF) {  // missed a capture: start over from this one
            TIM16->SR = ~TIM_SR_CC1OF;
            have_previous = false;
        }
        if (have_previous) {
            total_ticks += static_cast<uint16_t>(now - previous);
            counted++;
        }
        previous = now;
        have_previous = true;
        waited_from = DWT->CYCCNT;
    }
    __enable_irq();

    TIM16->CR1 = 0;
    TIM16->TISEL = 0;
    LL_TIM_DisableHSE32(TIM16);
    __HAL_RCC_TIM16_CLK_DISABLE();
    if (counted < captures || total_ticks == 0) {
        return 0.0f;
    }
    return timer_hz * static_cast<float>(PERIODS_PER_CAPTURE) * static_cast<float>(counted) /
           static_cast<float>(total_ticks);
}


float measure_lsi_hz() {
    RCC->CSR |= RCC_CSR_LSION;
    const uint32_t start_ms = millis();
    while (!(RCC->CSR & RCC_CSR_LSIRDY)) {
        if (millis() - start_ms > 10) {
            return 0.0f;
        }
    }
    return measure_tim16_input_hz(LL_TIM_TIM16_TI1_RMP_LSI, 100);
}


uint32_t cycles() {
    return DWT->CYCCNT;
}


float cycles_to_us(uint32_t cycle_count) {
    return static_cast<float>(cycle_count) / (static_cast<float>(SystemCoreClock) / 1e6f);
}


const char* uid() {
    return _uid;
}


const char* reset_flags() {
    return _reset_flags;
}


uint32_t reset_flags_raw() {
    return _reset_flags_raw;
}


uint32_t keep_read(int index) {
    return (index >= 0 && index < KEEP_WORDS) ? _backup_read(index) : 0;
}


void keep_write(int index, uint32_t value) {
    if (index >= 0 && index < KEEP_WORDS) {
        _backup_write(index, value);
    }
}


void keep_clear() {
    for (int i = 0; i < KEEP_WORDS; i++) {
        _backup_write(i, 0);
    }
}


// Called by HardFault_Handler below with the stacked registers (r0, r1, r2, r3, r12, lr, pc, psr)
extern "C" __attribute__((used)) void bench_hard_fault(const uint32_t* frame) {
    _frame_lr = frame[5];
    _frame_pc = frame[6];
    _frame_psr = frame[7];

    _backup_write(FAULT_KIND_WORD, KIND_HARDFAULT);
    _backup_write(FAULT_PC_WORD, _frame_pc);
    _backup_write(FAULT_LR_WORD, _frame_lr);
    _backup_write(FAULT_PSR_WORD, _frame_psr);
    _backup_write(FAULT_CFSR_WORD, SCB->CFSR);
    _backup_write(FAULT_HFSR_WORD, SCB->HFSR);
    _backup_write(FAULT_BFAR_WORD, SCB->BFAR);
    _backup_write(FAULT_MMFAR_WORD, SCB->MMFAR);
    _backup_write(FAULT_MAGIC_WORD, FAULT_MAGIC);

    _fault_led(true);
    _raw_begin();
    _print_hard_fault();

#ifdef BENCH_BKPT_ON_FAULT
    // Stop here, with the stack intact, for `pio debug`. Off unless asked for: the core's debug-enable bit (C_DEBUGEN)
    // stays set after OpenOCD flashes the board, until a power cycle, so with no debugger attached the board would
    // halt here instead of resetting
    if (CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk) {
        __BKPT(0);
    }
#endif
    _fault_finish(_print_hard_fault);
}

}  // namespace bench


// Replaces the core's HardFault_Handler (an endless loop). Finds the stacked registers (on the main or process stack,
// from EXC_RETURN in lr) and hands them to bench::bench_hard_fault()
extern "C" __attribute__((naked)) void HardFault_Handler(void) {
    __asm volatile(
        "tst lr, #4            \n"
        "ite eq                \n"
        "mrseq r0, msp         \n"
        "mrsne r0, psp         \n"
        "b bench_hard_fault    \n");
}


// Error_Handler() and _Error_Handler() in the test builds (see bench_error.h). HAL setup code calls them on failure, e.g.
// SystemClock_Config() when the crystal doesn't start, so this can run before setup()
extern "C" void bench_error_handler(const char* msg, int val) {
    using namespace bench;
    _hal_error_file = _file_tail(msg);
    _hal_error_line = val;

    _backup_write(FAULT_KIND_WORD, KIND_HAL_ERROR);
    _backup_write(FAULT_LR_WORD, static_cast<uint32_t>(val));
    char file[FAULT_FILE_WORDS * 4] = {};
    strncpy(file, _hal_error_file, sizeof(file));
    for (int i = 0; i < FAULT_FILE_WORDS; i++) {
        uint32_t word = 0;
        memcpy(&word, &file[i * 4], 4);
        _backup_write(FAULT_FILE_WORD + i, word);
    }
    _backup_write(FAULT_MAGIC_WORD, FAULT_MAGIC);

    _fault_led(true);
    _raw_begin();
    _print_hal_error();
    _fault_finish(_print_hal_error);
}


// Unity calls these around every test. Tests that need them define their own, which replace these
extern "C" __attribute__((weak)) void setUp(void) {}
extern "C" __attribute__((weak)) void tearDown(void) {}
