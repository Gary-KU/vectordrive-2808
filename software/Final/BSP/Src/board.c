#include "board.h"
#include "gd32c103.h"
#include <stddef.h>

/* GD32C103CBT6, 8 MHz HXTAL. No blocking sensor I/O at PWM priority. */
#define EN_PIN              (1u << 4)
#define LED_PIN             (1u << 13)
#define BUTTON_PIN          (1u << 12)
#define I2C_SCL             (1u << 6)
#define I2C_SDA             (1u << 7)
#define AS5600_ADDRESS      0x36u
#define TX_SIZE             1024u
#define RX_SIZE             128u

static volatile uint32_t faults;
static uint32_t reset_cause;
static volatile bool initialized;
static volatile bool sampling;
static volatile bool driver_enabled;
static volatile bool driver_enable_pending;
static uint32_t driver_prepare_sequence;
static volatile uint32_t millis;
static volatile uint64_t elapsed_cycles;
static volatile uint32_t epoch_cycle;
static volatile uint32_t adc_sequence;
static volatile uint32_t last_adc_cycle;
/* Debugger-readable timing diagnostics. These count software IRQ entries and
 * observed pending flags, not every physical ADC trigger (EOC is only one bit).
 * Durations cover the C ISR body including the application callback; exception
 * entry/exit, compiler prologue/epilogue and final diagnostic stores are extra.
 * Read while halted for a coherent snapshot; no diagnostic changes protection.
 */
volatile uint32_t board_adc_irq_count;
volatile uint32_t board_adc_spurious_count;
volatile uint32_t board_adc_isr_last_cycles;
volatile uint32_t board_adc_isr_max_cycles;
volatile uint32_t board_adc_entry_last_cycles;
volatile uint32_t board_adc_entry_min_cycles;
volatile uint32_t board_adc_entry_max_cycles;
volatile uint32_t board_adc_pending_count;
volatile uint32_t board_adc_elapsed_overrun_count;
volatile uint32_t board_adc_sync_error_count;
static uint32_t adc_previous_entry_cycle;
static uint32_t last_fed_sequence;
static bool watchdog_started;
static volatile uint16_t tx_head, tx_tail, rx_head, rx_tail;
static char tx_buffer[TX_SIZE], rx_buffer[RX_SIZE];
static volatile uint32_t tx_dropped, rx_dropped;
static BoardEncoderStatus encoder_status = BOARD_ENCODER_NOT_READ;


uint32_t Board_EnterCritical(void)
{
    uint32_t saved = __get_PRIMASK();
    __disable_irq();
    __DMB();
    return saved;
}

void Board_PrepareConfigurationReset(void)
{
    __disable_irq();
    GPIOA->BC = EN_PIN;
    driver_enabled = false;
    driver_enable_pending = false;
    sampling = false;
    TIMER2->CTL0 = 0u;
    TIMER1->CHCTL2 = 0u;
    SCB->ICSR = SCB_ICSR_PENDSVCLR_Msk;
    TIMER1->CTL0 &= ~BIT(0);
    ADC0->CTL0 &= ~ADC_EOCIE;
    ADC0->CTL1 &= ~(ADC_TRIGGER | ADC_ENABLE);
    ADC1->CTL1 &= ~(ADC_TRIGGER | ADC_ENABLE);
    NVIC_DisableIRQ(ADC0_1_IRQn);
    /* This feed is legal only in this terminal path: physical output is off,
     * ADC is intentionally stopped, and reset follows within the flash bound. */
    if (watchdog_started) FWDGT->CTL = 0xaaaau;
    __DSB();
}

void Board_ExitCritical(uint32_t previous_primask)
{
    __DMB();
    __set_PRIMASK(previous_primask);
}

static void shutdown(uint32_t reason)
{
    /* The GPIO clock is enabled before anything that may fail at boot. */
    GPIOA->BC = EN_PIN;
    driver_enabled = false;
    driver_enable_pending = false;
    TIMER2->CTL0 = 0u;
    TIMER1->CHCTL2 = 0u;
    faults |= reason;
}

static bool wait_bit(volatile uint32_t *reg, uint32_t bit, bool set)
{
    /* Also works before DWT and the system clock are configured. Bounded even
     * with a failed crystal; the exact startup timeout is not a timebase. */
    uint32_t attempts = 2000000u;
    while (((*reg & bit) != 0u) != set) {
        if (--attempts == 0u) { return false; }
    }
    return true;
}

static bool clock_init(void)
{
    /* Reset clock IRC8M. Select normal LDO voltage before enabling PLL.
     * x15 is NOT an encoding on C103. Use PREDV0 /2, PLLMF=11101 (x30). */
    RCU->CTL |= BIT(0);
    if (!wait_bit(&RCU->CTL,BIT(1),true)) return false;
    RCU->CFG0 &= ~3u;
    for (unsigned wait=2000000; RCU->CFG0 & 12u; ) if (!--wait) return false;
    RCU->CTL &= ~BIT(24);
    if (!wait_bit(&RCU->CTL,BIT(25),false)) return false;
    RCU->APB1EN |= BIT(28);
    PMU_CTL=(PMU_CTL & ~(3u<<14)) | BIT(14);
    FMC->WS = (FMC->WS & ~7u) | BIT(15) | BIT(10) | BIT(9) | BIT(4) | 3u; /* 64-bit PGW, D/I cache, prefetch, 3 WS */
    RCU->CTL |= BIT(16);
    if (!wait_bit(&RCU->CTL,BIT(17),true)) return false;
    RCU->CFG1 = 1u;
    RCU->CFG0 = BIT(29)|(13u<<18)|BIT(17)|BIT(16)|BIT(14)|(4u<<8);
    RCU->CTL |= BIT(24);
    if (!wait_bit(&RCU->CTL,BIT(25),true)) return false;
    RCU->CFG0 |= 2u;
    for (unsigned wait=2000000; (RCU->CFG0 & 12u)!=8u;) if (!--wait) return false;
    RCU->CTL |= BIT(19);
    SystemCoreClock = BOARD_CORE_HZ;
    return true;
}

static void delay_cycles(uint32_t clocks)
{
    uint32_t started = DWT->CYCCNT;
    while ((uint32_t)(DWT->CYCCNT - started) < clocks) { __NOP(); }
}

static bool adc_wait(GdAdc *adc, uint32_t mask)
{
    uint32_t started = DWT->CYCCNT;
    while ((adc->CTL1 & mask) != 0u) {
        if ((uint32_t)(DWT->CYCCNT - started) > BOARD_CORE_HZ / 100u) {
            return false;
        }
    }
    return true;
}

static bool adc_calibrate(GdAdc *adc)
{
    adc->CTL1 = ADC_ENABLE;
    delay_cycles(BOARD_CORE_HZ / 100000u); /* 10 us, > two ADC clocks. */
    adc->CTL1 |= ADC_RSTCAL;
    if (!adc_wait(adc, ADC_RSTCAL)) { return false; }
    adc->CTL1 |= ADC_CAL;
    return adc_wait(adc, ADC_CAL);
}

static void gpio_init(void)
{
    RCU->APB2EN |= BIT(0) | BIT(2) |
                     BIT(3) | BIT(4);
    GPIOA->BC = EN_PIN;
    /* PA0/1/2: TIMER1 CH0/1/2, AF push-pull 2 MHz. PA4: common EN. */
    GPIOA->CTL0 = (GPIOA->CTL0 & ~0x000f0fffu) | 0x00020aaau;
    /* PA9 TX AF push-pull, PA10 RX floating input. */
    GPIOA->CTL1 = (GPIOA->CTL1 & ~0x00000ff0u) | 0x000004a0u;
    GPIOB->BOP = I2C_SCL | I2C_SDA | BUTTON_PIN;
    /* PB0/PB1 analog, PB6/7 released (external pull-ups). */
    GPIOB->CTL0 = (GPIOB->CTL0 & ~0xff0000ffu) | 0xee000000u;
    GPIOB->CTL1 = (GPIOB->CTL1 & ~(0xfu << 16)) | (0x8u << 16);
    GPIOC->BC = LED_PIN;
    GPIOC->CTL1 = (GPIOC->CTL1 & ~(0xfu << 20)) | (0x2u << 20);
}

static void pwm_init(void)
{
    RCU->APB1EN |= 3u;
    RCU->APB1RST |= 3u;
    RCU->APB1RST &= ~3u;
    TIMER1->PSC=0;
    TIMER1->CAR=BOARD_PWM_PERIOD;
    TIMER1->CH0CV=TIMER1->CH1CV=TIMER1->CH2CV=BOARD_PWM_PERIOD/2;
    TIMER1->CH3CV=BOARD_SAMPLE_CV;
    /* PWM0 + compare preload on all four channels. CH3 stays internal. */
    TIMER1->CHCTL0=TIMER1->CHCTL1=0x6868;
    TIMER1->CHCTL2=0x111;
    TIMER1->CTL0=(3u<<5)|BIT(7);
    TIMER1->SWEVG=1;
    TIMER1->INTF=0;
    TIMER1->CTL1=7u<<4;
    /* UM 12.4.9: ADC0 has TIMER2_TRGO but no TIMER1_TRGO input.
     * TIMER2 restart mode on ITI1=TIMER1_TRGO emits update as TRGO. */
    TIMER2->PSC=0;
    TIMER2->CAR=65535;
    TIMER2->SWEVG=1;
    TIMER2->INTF=0;
    TIMER2->SMCFG=(1u<<4)|4u;
    TIMER2->CTL1=2u<<4;
}

static bool adc_init(void)
{
    const unsigned pair=BIT(9)|BIT(10);
    RCU->APB2EN |= pair;
    RCU->APB2RST |= pair;
    RCU->APB2RST &= ~pair;
    /* GD32C10x UM 12.5: routine synchronous pair, DMA bit required
     * even with CPU EOC reads; 0101 is reserved on this device. */
    ADC0->SAMPT1=2u<<24; ADC1->SAMPT1=2u<<27;
    ADC0->RSQ0=ADC1->RSQ0=0;
    ADC0->RSQ2=8; ADC1->RSQ2=9;
    if(!adc_calibrate(ADC0) || !adc_calibrate(ADC1)) return false;
    ADC0->CTL1=ADC_ENABLE | (4u<<17) | BIT(8);
    ADC1->CTL1=ADC_ENABLE | (7u<<17);
    ADC0->STAT=ADC1->STAT=0;
    ADC0->CTL0=(6u<<16)|ADC_EOCIE;
    NVIC_SetPriority(ADC0_1_IRQn,0);
    NVIC_ClearPendingIRQ(ADC0_1_IRQn);
    NVIC_EnableIRQ(ADC0_1_IRQn);
    return true;
}

static void uart_init(void)
{
    RCU->APB2EN |= BIT(14);
    RCU->APB2RST |= BIT(14);
    RCU->APB2RST &= ~BIT(14);
    USART0->BAUD = 1042u; /* 120 MHz / 115200 */
    USART0->CTL0 = USART_UEN | USART_REN | USART_TEN | USART_RBNEIE;
    NVIC_SetPriority(USART0_IRQn, 2u);
    NVIC_ClearPendingIRQ(USART0_IRQn);
    NVIC_EnableIRQ(USART0_IRQn);
}

bool Board_Init(void)
{
    /* First software operation affecting the motor is force-low common EN. */
    RCU->APB2EN |= BIT(2);
    GPIOA->BC = EN_PIN;
    GPIOA->CTL0 = (GPIOA->CTL0 & ~(0xfu << 16)) | (0x2u << 16);
    reset_cause = RCU->RSTSCK;
    RCU->RSTSCK |= BIT(24);
    if (!clock_init()) { shutdown(BOARD_FAULT_CLOCK); return false; }
    MMIO(0xe000edfc) |= BIT(24);
    DWT->CYCCNT = 0u;
    DWT->CTRL |= 1u;
    epoch_cycle = DWT->CYCCNT;
    if (SysTick_Config(BOARD_CORE_HZ / 1000u) != 0u) {
        shutdown(BOARD_FAULT_CLOCK); return false;
    }
    NVIC_SetPriority(SysTick_IRQn, 1u);
    NVIC_SetPriority(PendSV_IRQn, 2u);
    gpio_init();
    pwm_init();
    uart_init();
    if (!adc_init()) { shutdown(BOARD_FAULT_ADC_INIT); return false; }
    initialized = true;
    return true;
}

bool Board_StartSampling(void)
{
    if (!initialized || faults != 0u) { return false; }
    if (sampling) { return true; }
#if BOARD_WATCHDOG_ENABLE
    RCU->RSTSCK |= BIT(0);
    if (!wait_bit(&RCU->RSTSCK, BIT(1), true)) {
        shutdown(BOARD_FAULT_WATCHDOG); return false;
    }
    /* Prescaler /64, 63 counts: 100.8 ms nominal at 40 kHz LSI. */
    /* Start first, then configure and wait for the kernel register updates,
     * using the independent IRC40K clock. */
    FWDGT->CTL = 0xccccu;
    FWDGT->CTL = 0x5555u;
    FWDGT->PSC = 4u;
    FWDGT->RLD = 62u;
    uint32_t started = DWT->CYCCNT;
    while (FWDGT->STAT != 0u) {
        if ((uint32_t)(DWT->CYCCNT - started) > BOARD_CORE_HZ / 100u) {
            shutdown(BOARD_FAULT_WATCHDOG); return false;
        }
    }
    FWDGT->CTL = 0xaaaau;
    watchdog_started = true;
#endif
    last_fed_sequence = adc_sequence;
    ADC0->STAT = 0u;
    ADC1->STAT = 0u;
    sampling = true;
    ADC1->CTL1 |= ADC_TRIGGER;
    ADC0->CTL1 |= ADC_TRIGGER;
    TIMER1->CNT = 0u;
    TIMER2->CTL0 = 1u;
    TIMER1->CTL0 |= 1u;
    return true;
}

void Board_SetPwm(float u, float v, float w)
{
    /* Ordered comparisons also reject NaN and +/-infinity without libm. */
    if (!(u >= BOARD_PWM_MIN_DUTY && u <= BOARD_PWM_MAX_DUTY &&
          v >= BOARD_PWM_MIN_DUTY && v <= BOARD_PWM_MAX_DUTY &&
          w >= BOARD_PWM_MIN_DUTY && w <= BOARD_PWM_MAX_DUTY)) {
        shutdown(BOARD_FAULT_PWM);
        return;
    }
    /* While EN is off, only preload an equal-duty vector. On the 4015
     * and 2808 this is 0% on all inputs, with no PWM edges at turn-on. */
    if (!driver_enabled) u = v = w = BOARD_PWM_MIN_DUTY;
    /* Volatile integer temporaries require all three floating-point
     * conversions to finish before UDIS is asserted, with either toolchain. */
    volatile const uint32_t compare_u = (uint32_t)(u * (float)BOARD_PWM_PERIOD + 0.5f);
    volatile const uint32_t compare_v = (uint32_t)(v * (float)BOARD_PWM_PERIOD + 0.5f);
    volatile const uint32_t compare_w = (uint32_t)(w * (float)BOARD_PWM_PERIOD + 0.5f);
    Board_SetPwmTicks(compare_u, compare_v, compare_w);
}

void Board_SetPwmTicks(uint32_t compare_u, uint32_t compare_v, uint32_t compare_w)
{
    const uint32_t top = BOARD_PWM_PERIOD * BOARD_PWM_MAX_DUTY_PERMILLE / 1000u;
    if (compare_u > top || compare_v > top || compare_w > top) {
        shutdown(BOARD_FAULT_PWM); return;
    }
    /* Atomic three-phase preload transfer: suppress a possible update event
     * during these writes, rather than exposing a partially updated vector. */
    TIMER1->CTL0 |= BIT(1);
    TIMER1->CH0CV = compare_u;
    TIMER1->CH1CV = compare_v;
    TIMER1->CH2CV = compare_w;
    __DSB();
    TIMER1->CTL0 &= ~BIT(1);
}

void Board_SetDriverEnabled(bool enabled)
{
    if (!enabled) {
        GPIOA->BC = EN_PIN;
        driver_enabled = false;
        driver_enable_pending = false;
        return;
    }
    uint32_t key = Board_EnterCritical();
    if (initialized && sampling && faults == 0u && adc_sequence != 0u &&
        (uint32_t)(DWT->CYCCNT - last_adc_cycle) < BOARD_DRIVER_FRESH_CYCLES) {
        if (!driver_enabled && !driver_enable_pending) {
            /* Board_SetPwm ran before this call. Wait for another synchronized
             * ADC sample so TIMER1 has transferred the neutral shadow values. */
            driver_prepare_sequence = adc_sequence;
            driver_enable_pending = true;
        } else if (!driver_enabled && adc_sequence != driver_prepare_sequence) {
            GPIOA->BOP = EN_PIN;
            driver_enabled = true;
            driver_enable_pending = false;
            /* The next control callback may preload the first drive vector.
             * Its ADC sample still sees the enabled, neutral bridge. */
        }
    }
    Board_ExitCritical(key);
}

bool Board_DriverEnabled(void) { return driver_enabled; }
uint32_t Board_FaultFlags(void) { return faults; }
uint32_t Board_ResetCause(void) { return reset_cause; }
uint32_t Board_CycleCount(void) { return DWT->CYCCNT; }
uint32_t Board_Millis(void) { return millis; }

uint32_t Board_Micros32(void)
{
    uint32_t key = Board_EnterCritical();
    uint64_t cycles = elapsed_cycles + (uint32_t)(DWT->CYCCNT - epoch_cycle);
    Board_ExitCritical(key);
    return (uint32_t)(cycles / (BOARD_CORE_HZ / 1000000u));
}

void Board_FeedWatchdog(void)
{
    if (watchdog_started && faults == 0u && adc_sequence != last_fed_sequence &&
        (uint32_t)(DWT->CYCCNT - last_adc_cycle) < 4u * (BOARD_CORE_HZ / BOARD_ADC_HZ)) {
        last_fed_sequence = adc_sequence;
        FWDGT->CTL = 0xaaaau;
    }
}

bool Board_ButtonPressed(void) { return (GPIOB->ISTAT & BUTTON_PIN) == 0u; }
void Board_SetLed(bool on) { GPIOC->BOP = on ? LED_PIN : LED_PIN << 16; }

bool Board_UartRead(char *character)
{
    if (character == NULL || rx_head == rx_tail) { return false; }
    *character = rx_buffer[rx_tail];
    rx_tail = (uint16_t)((rx_tail + 1u) & (RX_SIZE - 1u));
    return true;
}

void Board_UartDiscardInput(void)
{
    uint32_t key = Board_EnterCritical();
    rx_tail = rx_head;
    Board_ExitCritical(key);
}

void Board_UartWrite(const char *text)
{
    if (text == NULL) { return; }
    while (*text != '\0') {
        uint16_t next = (uint16_t)((tx_head + 1u) & (TX_SIZE - 1u));
        if (next == tx_tail) {
            while (*text++ != '\0') { ++tx_dropped; }
            return;
        }
        tx_buffer[tx_head] = *text++;
        __DMB();
        tx_head = next;
        USART0->CTL0 |= USART_TBEIE;
    }
}

uint32_t Board_UartTxDropped(void) { return tx_dropped; }
uint32_t Board_UartRxDropped(void) { return rx_dropped; }

void SysTick_Handler(void)
{
    /* ADC can preempt SysTick and itself call Micros32. Keep the 64-bit epoch
     * and 32-bit reference coherent with one very short critical section. */
    uint32_t key = Board_EnterCritical();
    uint32_t now = DWT->CYCCNT;
    elapsed_cycles += (uint32_t)(now - epoch_cycle);
    epoch_cycle = now;
    ++millis;
    Board_ExitCritical(key);
}

void USART0_IRQHandler(void)
{
    uint32_t status = USART0->STAT;
    if ((status & (USART_RBNE | USART_ORERR | USART_FERR | USART_NERR)) != 0u) {
        char received = (char)USART0->DATA; /* SR then DR clears receive errors. */
        if ((status & (USART_ORERR | USART_FERR | USART_NERR)) != 0u) {
            ++rx_dropped;
        } else if ((status & USART_RBNE) != 0u) {
            uint16_t next = (uint16_t)((rx_head + 1u) & (RX_SIZE - 1u));
            if (next != rx_tail) {
                rx_buffer[rx_head] = received;
                __DMB();
                rx_head = next;
            } else { ++rx_dropped; }
        }
    }
    if ((status & USART_TBE) != 0u && (USART0->CTL0 & USART_TBEIE) != 0u) {
        if (tx_tail != tx_head) {
            USART0->DATA = (uint8_t)tx_buffer[tx_tail];
            tx_tail = (uint16_t)((tx_tail + 1u) & (TX_SIZE - 1u));
        } else { USART0->CTL0 &= ~USART_TBEIE; }
    }
}

/* FP32 current control at PWM priority. A lower priority, bounded 2 kHz
 * supervisor handles the legacy modes, management and calibration. */
static volatile bool supervisor_pending;
static volatile uint16_t supervisor_u, supervisor_w;
static uint32_t supervisor_div;
void PendSV_Handler(void)
{
    if (sampling && supervisor_pending) App_OnAdcSample(supervisor_u, supervisor_w);
    supervisor_pending = false;
}

static void adc_record_duration(uint32_t entry_cycle)
{
    uint32_t elapsed = (uint32_t)(DWT->CYCCNT - entry_cycle);
    board_adc_isr_last_cycles = elapsed;
    if (elapsed > board_adc_isr_max_cycles) board_adc_isr_max_cycles = elapsed;
}

void ADC0_1_IRQHandler(void)
{
    uint32_t entry_cycle = DWT->CYCCNT;
    if (++board_adc_irq_count > 1u) {
        uint32_t interval = (uint32_t)(entry_cycle - adc_previous_entry_cycle);
        board_adc_entry_last_cycles = interval;
        if (board_adc_entry_min_cycles == 0u || interval < board_adc_entry_min_cycles)
            board_adc_entry_min_cycles = interval;
        if (interval > board_adc_entry_max_cycles) board_adc_entry_max_cycles = interval;
    }
    adc_previous_entry_cycle = entry_cycle;
    if ((ADC0->STAT & ADC_EOC) == 0u) {
        ++board_adc_spurious_count;
        adc_record_duration(entry_cycle);
        return;
    }
    /* One RDATA read captures the two channels from the same trigger. */
    const uint32_t slave_status=ADC1->STAT;
    const uint32_t pair=ADC0->RDATA;
    const uint16_t raw_u=pair & 4095u, raw_w=(pair>>16)&4095u;
    if (!(slave_status & ADC_EOC)) {
        ++board_adc_sync_error_count;
        shutdown(BOARD_FAULT_ADC_SYNC);
        adc_record_duration(entry_cycle);
        return;
    }
    (void)ADC1->RDATA;
    if (board_adc_irq_count>1 && board_adc_entry_last_cycles >=
            2u*(BOARD_CORE_HZ/BOARD_ADC_HZ)) {
        ++board_adc_elapsed_overrun_count;
        shutdown(BOARD_FAULT_ADC_OVERRUN);
        return;
    }
    last_adc_cycle = entry_cycle;
    ++adc_sequence;
    App_OnCarrier(raw_u, raw_w);
    if (++supervisor_div == BOARD_ADC_HZ / 2000u) {
        supervisor_div = 0u;
        if (supervisor_pending) {
            ++board_adc_elapsed_overrun_count;
            shutdown(BOARD_FAULT_ADC_OVERRUN);
        } else {
            supervisor_u = raw_u; supervisor_w = raw_w;
            supervisor_pending = true;
            SCB->ICSR = SCB_ICSR_PENDSVSET_Msk;
        }
    }
    bool pending = (ADC0->STAT & ADC_EOC) != 0u;
    bool elapsed_overrun = (uint32_t)(DWT->CYCCNT - entry_cycle) >= BOARD_CORE_HZ / BOARD_ADC_HZ;
    if (pending) ++board_adc_pending_count;
    if (elapsed_overrun) ++board_adc_elapsed_overrun_count;
#if BOARD_ADC_OVERRUN_TOLERANT
    /* Bring-up: a pending EOC is self-correcting (the NVIC re-enters this
     * handler). Do not latch an overrun fault while validating spin. */
#else
    if (pending || elapsed_overrun) {
        shutdown(BOARD_FAULT_ADC_OVERRUN);
    }
#endif
    adc_record_duration(entry_cycle);
}

static void exception_stop(void)
{
    __disable_irq();
    shutdown(BOARD_FAULT_EXCEPTION);
    /* IWDG resets a running system. Before sampling starts EN stays low. */
    for (;;) { __NOP(); }
}

void NMI_Handler(void) { exception_stop(); }
void HardFault_Handler(void) { exception_stop(); }
void MemManage_Handler(void) { exception_stop(); }
void BusFault_Handler(void) { exception_stop(); }
void UsageFault_Handler(void) { exception_stop(); }

/* AS5600 hardware I2C ------------------------------------------------------ */
static uint32_t encoder_sample_us;
static uint16_t encoder_raw12;
uint16_t Board_EncoderRaw12(void) { return encoder_raw12; }
uint32_t Board_EncoderSampleMicros(void) { return encoder_sample_us; }

static BoardEncoderStatus encoder_publish_angle(const uint8_t data[3], uint32_t sample_us, float *radians)
{
    const uint8_t status = data[0];
    if ((status & (1u << 5)) == 0u) {
        return BOARD_ENCODER_NO_MAGNET;
    }
    if ((status & (1u << 4)) != 0u) {
        return BOARD_ENCODER_MAGNET_WEAK;
    }
    if ((status & (1u << 3)) != 0u) {
        return BOARD_ENCODER_MAGNET_STRONG;
    }
    uint16_t raw = (uint16_t)((((uint16_t)data[1] << 8) | data[2]) & 0x0fffu);
    encoder_raw12 = raw;
    *radians = (float)raw * (6.2831853071795864769f / 4096.0f);
    encoder_sample_us = sample_us;
    return BOARD_ENCODER_OK;
}

/* I2C0 uses APB1 at 60 MHz. The regular profile uses 400 kHz at 2:1 duty.
 * Configure and verify SF=11 by IRQ/DMA before publishing any angle.
 * DMA0 channel 6 removes RXNE service from the current-loop IRQ path. */
#ifndef MOTOR_ENCODER_I2C_KHZ
#define MOTOR_ENCODER_I2C_KHZ 400
#endif
#ifndef MOTOR_ENCODER_I2C_DIAGNOSTICS
#define MOTOR_ENCODER_I2C_DIAGNOSTICS 0
#endif
typedef enum {
    ENC_IDLE, ENC_START_WRITE, ENC_ADDRESS_WRITE, ENC_REGISTER, ENC_WRITE_END,
    ENC_START_READ, ENC_ADDRESS_READ, ENC_DMA_RX, ENC_WAIT_STOP, ENC_COMPLETE, ENC_FAILED,
    ENC_RECOVER, ENC_STATE_COUNT
} EncoderTransfer;

static volatile EncoderTransfer encoder_transfer;
static bool encoder_hardware;
enum { CONF_READ, CONF_WRITE, CONF_VERIFY, ANGLE_READ };
static volatile uint8_t encoder_job;
static uint8_t conf_high;
static uint8_t encoder_dma_data[3];
static uint32_t encoder_transfer_us;
static volatile uint32_t encoder_observed_us;
volatile uint32_t board_encoder_dma_complete, board_encoder_dma_error;

#if MOTOR_ENCODER_I2C_DIAGNOSTICS
/* SWD-only counters indexed by EncoderTransfer. No bus or console traffic. */
typedef struct {
    uint32_t starts, starts_busy, software_probe_failed, angle_rejected, max_complete_us;
    uint32_t bus_error, arbitration_lost, overrun, dma_error;
    uint32_t last_failure_state, last_failure_us, last_sr1, last_sr2;
    uint32_t last_cr1, last_dma_remaining, last_gpio;
    uint32_t nacks[ENC_STATE_COUNT], timeouts[ENC_STATE_COUNT], sample_wait[ENC_STATE_COUNT];
} EncoderI2cDiagnostics;
volatile EncoderI2cDiagnostics g_encoder_i2c_diagnostics;

static void encoder_record_failure(uint32_t sr1, uint32_t dma_isr, uint32_t elapsed_us)
{
    const EncoderTransfer state = encoder_transfer;
    g_encoder_i2c_diagnostics.last_failure_state = state;
    g_encoder_i2c_diagnostics.last_failure_us = elapsed_us;
    g_encoder_i2c_diagnostics.last_sr1 = sr1;
    /* The transaction is already being abandoned. Snapshot SR2 only here,
     * since reading it after SR1 can clear ADDR during a live transaction. */
    g_encoder_i2c_diagnostics.last_sr2 = I2C0->STAT1;
    g_encoder_i2c_diagnostics.last_cr1 = I2C0->CTL0;
    g_encoder_i2c_diagnostics.last_dma_remaining = DMA0_Channel6->CNT;
    g_encoder_i2c_diagnostics.last_gpio = GPIOB->ISTAT & (I2C_SCL | I2C_SDA);
    if (sr1 & I2C_STAT0_AERR) ++g_encoder_i2c_diagnostics.nacks[state];
    if (sr1 & I2C_STAT0_BERR) ++g_encoder_i2c_diagnostics.bus_error;
    if (sr1 & I2C_STAT0_LOSTARB) ++g_encoder_i2c_diagnostics.arbitration_lost;
    if (sr1 & I2C_STAT0_OUERR) ++g_encoder_i2c_diagnostics.overrun;
    if (dma_isr & DMA_ERRIF6) ++g_encoder_i2c_diagnostics.dma_error;
    if (!(sr1 & (I2C_STAT0_BERR | I2C_STAT0_LOSTARB | I2C_STAT0_AERR | I2C_STAT0_OUERR)) &&
        !(dma_isr & DMA_ERRIF6)) ++g_encoder_i2c_diagnostics.timeouts[state];
}
#endif

static void encoder_i2c_clear_bus(void)
{
    /* Foreground-only recovery when a slave holds SDA low after a warm reset.
     * IRQs remain enabled so 20 kHz ADC and CAN preempt freely. */
    if ((GPIOB->ISTAT & I2C_SDA) != 0u) return;
    const uint32_t half_bit = BOARD_CORE_HZ / 200000u; /* 5 us (~100 kHz) */
    GPIOB->BOP = I2C_SCL | I2C_SDA;
    GPIOB->CTL0 = (GPIOB->CTL0 & ~0xff000000u) | 0x66000000u;
    delay_cycles(half_bit);
    for (unsigned pulse = 0u; pulse < 9u && (GPIOB->ISTAT & I2C_SDA) == 0u; ++pulse) {
        GPIOB->BC = I2C_SCL;
        delay_cycles(half_bit);
        GPIOB->BOP = I2C_SCL;
        delay_cycles(half_bit);
    }
    GPIOB->BC = I2C_SDA;
    delay_cycles(half_bit);
    GPIOB->BOP = I2C_SCL;
    delay_cycles(half_bit);
    GPIOB->BOP = I2C_SDA;
    delay_cycles(half_bit);
    GPIOB->CTL0 = (GPIOB->CTL0 & ~0xff000000u) | 0xee000000u;
}

static void encoder_i2c_init(void)
{
    RCU->APB1EN |= BIT(21);
    RCU->AHBEN |= BIT(0);
    I2C0->CTL0 = 0u;
    /* External pull-ups; release a stuck SDA line before re-enabling I2C0. */
    encoder_i2c_clear_bus();
    encoder_job = CONF_READ;
    I2C0->CTL0 = I2C_CTL0_SRESET;
    I2C0->CTL0 = 0u;
    I2C0->CTL1 = 60u;
#if MOTOR_ENCODER_I2C_KHZ == 100
    I2C0->CKCFG = 300u; /* 60 MHz / (2 * 100 kHz), standard mode. */
    I2C0->RT = 61u; /* 1 us at 60 MHz, plus one cycle. */
#elif MOTOR_ENCODER_I2C_KHZ == 400
    I2C0->CKCFG = I2C_CKCFG_FAST | 50u;
    I2C0->RT = 19u;
#else
#error Unsupported encoder I2C clock
#endif
    I2C0->CTL0 = I2C_CTL0_I2CEN | I2C_CTL0_ACK;
    encoder_transfer = ENC_IDLE;
}

static void encoder_start(void)
{
    const uint32_t key = Board_EnterCritical();
#if MOTOR_ENCODER_I2C_DIAGNOSTICS
    ++g_encoder_i2c_diagnostics.starts;
    if (I2C0->STAT1 & I2C_STAT1_I2CBSY) ++g_encoder_i2c_diagnostics.starts_busy;
#endif
    encoder_transfer_us = Board_Micros32();
    encoder_transfer = ENC_START_WRITE;
    I2C0->CTL1 = 60u | I2C_CTL1_EVIE | I2C_CTL1_ERRIE;
    I2C0->CTL0 |= I2C_CTL0_START;
    Board_ExitCritical(key);
}

static void encoder_enable_interrupts(void)
{
    /* ADC current control keeps priority 0. These equal priorities serialize
     * the I2C event/error and DMA handlers with each other. */
    NVIC_SetPriority(I2C0_EV_IRQn, 2u);
    NVIC_SetPriority(I2C0_ER_IRQn, 2u);
    NVIC_SetPriority(DMA0_Channel6_IRQn, 2u);
    NVIC_ClearPendingIRQ(I2C0_EV_IRQn);
    NVIC_ClearPendingIRQ(I2C0_ER_IRQn);
    NVIC_ClearPendingIRQ(DMA0_Channel6_IRQn);
    NVIC_EnableIRQ(I2C0_EV_IRQn);
    NVIC_EnableIRQ(I2C0_ER_IRQn);
    NVIC_EnableIRQ(DMA0_Channel6_IRQn);
}

static void encoder_failed(void)
{
    I2C0->CTL1 = 60u; /* Disable I2C event/error IRQ and DMA requests. */
    DMA0_Channel6->CTL = 0u;
    DMA0->INTC = DMA_GIFC6;
    ++board_encoder_dma_error;
    encoder_transfer = ENC_RECOVER;
}

static void encoder_irq(void)
{
    const EncoderTransfer state = encoder_transfer;
    if (state < ENC_START_WRITE || state > ENC_DMA_RX) return;
    const uint32_t sr1 = I2C0->STAT0;
    const uint32_t dma_isr = DMA0->INTF;
    if ((sr1 & (I2C_STAT0_BERR | I2C_STAT0_LOSTARB | I2C_STAT0_AERR | I2C_STAT0_OUERR)) ||
        (dma_isr & DMA_ERRIF6)) {
#if MOTOR_ENCODER_I2C_DIAGNOSTICS
        encoder_record_failure(sr1, dma_isr, Board_Micros32() - encoder_transfer_us);
#endif
        encoder_failed();
        return;
    }

    switch (state) {
    case ENC_START_WRITE:
        if (sr1 & I2C_STAT0_SBSEND) {
            I2C0->DATA = AS5600_ADDRESS << 1u;
            encoder_transfer = ENC_ADDRESS_WRITE;
        }
        break;
    case ENC_ADDRESS_WRITE:
        if (sr1 & I2C_STAT0_ADDSEND) {
            (void)I2C0->STAT1;
            I2C0->DATA = encoder_job == ANGLE_READ ? 0x0bu : 0x07u;
            encoder_transfer = ENC_REGISTER;
        }
        break;
    case ENC_REGISTER:
        if (sr1 & I2C_STAT0_BTC) {
            if (encoder_job == CONF_WRITE) {
                I2C0->DATA = conf_high;
                encoder_transfer = ENC_WRITE_END;
            } else {
                I2C0->CTL0 |= I2C_CTL0_START;
                encoder_transfer = ENC_START_READ;
            }
        }
        break;
    case ENC_WRITE_END:
        if (sr1 & I2C_STAT0_BTC) {
            I2C0->CTL0 |= I2C_CTL0_STOP;
            I2C0->CTL1 = 60u;
            encoder_transfer = ENC_WAIT_STOP;
        }
        break;
    case ENC_START_READ:
        if (sr1 & I2C_STAT0_SBSEND) {
            I2C0->DATA = (AS5600_ADDRESS << 1u) | 1u;
            encoder_transfer = ENC_ADDRESS_READ;
        }
        break;
    case ENC_ADDRESS_READ:
        if (sr1 & I2C_STAT0_ADDSEND) {
            DMA0_Channel6->CTL = 0u;
            DMA0->INTC = DMA_GIFC6;
            DMA0_Channel6->PADDR = (uint32_t)(uintptr_t)&I2C0->DATA;
            DMA0_Channel6->MADDR = (uint32_t)(uintptr_t)encoder_dma_data;
            DMA0_Channel6->CNT = encoder_job == ANGLE_READ ? 3u : 2u;
            DMA0_Channel6->CTL = DMA_MNAGA | DMA_HIGH | DMA_FTFIE |
                                 DMA_ERRIE | DMA_CHEN;
            I2C0->CTL1 = 60u | I2C_CTL1_ERRIE | I2C_CTL1_DMAON | I2C_CTL1_DMALST;
            encoder_observed_us = Board_Micros32();
            (void)I2C0->STAT0; /* Re-read STAT0 immediately before STAT1 after CTL1 write. */
            (void)I2C0->STAT1; /* Clear ADDSEND after DMA and final-byte NACK are set. */
            encoder_transfer = ENC_DMA_RX;
        }
        break;
    case ENC_DMA_RX:
        if (DMA0->INTF & DMA_FTFIF6) {
            I2C0->CTL0 |= I2C_CTL0_STOP;
            I2C0->CTL1 = 60u;
            DMA0_Channel6->CTL = 0u;
            DMA0->INTC = DMA_GIFC6;
            __DMB();
            encoder_transfer = ENC_WAIT_STOP;
        }
        break;
    default:
        break;
    }
}

void I2C0_EV_IRQHandler(void) { encoder_irq(); }
void I2C0_ER_IRQHandler(void) { encoder_irq(); }
void DMA0_Channel6_IRQHandler(void) { encoder_irq(); }

void Board_EncoderService(void)
{
    if (!encoder_hardware) return;
    const EncoderTransfer state = encoder_transfer;
    if (state == ENC_RECOVER) {
        /* Reset I2C in foreground; no bit-bang transfer or delay loop. */
        encoder_i2c_init();
        encoder_transfer = ENC_FAILED;
    } else if (state >= ENC_START_WRITE && state <= ENC_WAIT_STOP) {
        const uint32_t elapsed_us = Board_Micros32() - encoder_transfer_us;
        if (state == ENC_WAIT_STOP && !(I2C0->CTL0 & I2C_CTL0_STOP) &&
            !(I2C0->STAT1 & I2C_STAT1_I2CBSY)) {
            ++board_encoder_dma_complete;
#if MOTOR_ENCODER_I2C_DIAGNOSTICS
            if (elapsed_us > g_encoder_i2c_diagnostics.max_complete_us)
                g_encoder_i2c_diagnostics.max_complete_us = elapsed_us;
#endif
            encoder_transfer = ENC_COMPLETE;
        } else if (elapsed_us > 1500u) {
            /* Close the race with the event or DMA IRQ before recovery. */
            const uint32_t key = Board_EnterCritical();
            if (encoder_transfer == state) {
#if MOTOR_ENCODER_I2C_DIAGNOSTICS
                encoder_record_failure(I2C0->STAT0, DMA0->INTF, elapsed_us);
#endif
                encoder_failed();
            }
            Board_ExitCritical(key);
        }
    }
}

BoardEncoderStatus Board_ReadEncoder(float *radians)
{
    if (!initialized || radians == NULL) return BOARD_ENCODER_NOT_READ;
    if (!encoder_hardware) {
        encoder_i2c_init();
        encoder_enable_interrupts();
        encoder_hardware = true;
        encoder_start();
        return encoder_status = BOARD_ENCODER_BUSY;
    }

    Board_EncoderService();
    if (encoder_transfer == ENC_COMPLETE) {
        if (encoder_job != ANGLE_READ) {
            if (encoder_job == CONF_READ) {
                conf_high = encoder_dma_data[0] | 3u;
                encoder_job = encoder_dma_data[0] == conf_high ? ANGLE_READ : CONF_WRITE;
            } else if (encoder_job == CONF_WRITE) encoder_job = CONF_VERIFY;
            else encoder_job = encoder_dma_data[0] == conf_high ? ANGLE_READ : CONF_READ;
            encoder_start();
            return encoder_status = BOARD_ENCODER_BUSY;
        }
        const BoardEncoderStatus result = encoder_publish_angle(encoder_dma_data, encoder_observed_us, radians);
#if MOTOR_ENCODER_I2C_DIAGNOSTICS
        if (result != BOARD_ENCODER_OK) ++g_encoder_i2c_diagnostics.angle_rejected;
#endif
        encoder_start();
        return encoder_status = result;
    }
#if MOTOR_ENCODER_I2C_DIAGNOSTICS
    ++g_encoder_i2c_diagnostics.sample_wait[encoder_transfer];
#endif
    if (encoder_transfer >= ENC_START_WRITE && encoder_transfer <= ENC_WAIT_STOP) {
        return encoder_status = BOARD_ENCODER_BUSY;
    }
    if (encoder_transfer == ENC_FAILED || encoder_transfer == ENC_IDLE) {
        encoder_start();
    }
    return encoder_status = BOARD_ENCODER_BUS_ERROR;
}

BoardEncoderStatus Board_EncoderStatus(void) { return encoder_status; }
