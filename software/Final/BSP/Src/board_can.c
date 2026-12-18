#include "board_can.h"
#include "compact_fast.h"
#include "app.h"
#include "board.h"
#include "can_config.h"
#include "can_protocol.h"
#include "fast_feedback_phase.h"
#include "group_current_wire.h"
#include "gd_can.h"
#include "gd_wire.h"
/* Each access advances the FD SRAM port. */
#ifndef GD_READ_FD
#define GD_READ_FD(box) ((box)->DATA0)
#define GD_WRITE_FD(box,word) ((box)->DATA0=(word))
#endif
#define CAN_PCLK_HZ 60000000u
#define CAN_TIME_QUANTA 20u
_Static_assert(CAN_BITRATE==1000000u && CAN_PCLK_HZ/(3*20)==CAN_BITRATE &&
               CAN_PCLK_HZ/(2*15)==2000000u,"CAN0 timing");
#define CAN_RX_SIZE             32u
#define CAN_ESTOP_RX_SIZE       8u
#define CAN_INIT_TIMEOUT_CYCLES (BOARD_CORE_HZ / 100u)
#define CAN_TX_TIMEOUT_MS       20u
#define CAN_PHASE_FAST_TX_US    (CAN_FD_ENABLE ? 750u : 1500u)
#define CAN_RX_PIN              (1u << 11)
#define CAN_TX_PIN              (1u << 12)
#define CAN_IRQ_PRIORITY        1u

#if CAN_NODE_ID < 1 || CAN_NODE_ID > 63
#error CAN_NODE_ID must be in 1..63
#endif
#if CAN_BITRATE != 125000u && CAN_BITRATE != 250000u && CAN_BITRATE != 500000u && CAN_BITRATE != 1000000u
#error Unsupported CAN0 bitrate
#endif
#if CAN_COMMAND_ID > 0x7ffu || CAN_ESTOP_ID > 0x7ffu || CAN_COMMAND_ID == CAN_ESTOP_ID
#error CAN receive identifiers must be distinct standard identifiers
#endif
#if CAN_PCLK_HZ % (CAN_BITRATE * CAN_TIME_QUANTA) != 0
#error CAN timing is not an exact division of PCLK1
#endif

static volatile BoardCanStatus status;
static BoardCanFrame rx_queue[CAN_RX_SIZE];
static volatile uint8_t rx_head, rx_tail;
static BoardCanEmergencyStop estop_rx_queue[CAN_ESTOP_RX_SIZE];
static volatile uint8_t estop_rx_head, estop_rx_tail;
static volatile uint8_t tx_pending, tx_aborting;
static uint8_t tx_fast;
static uint32_t tx_started_cycles[3], tx_lifetime_cycles[3];
static FastFeedbackPhase feedback_phase;
static uint32_t feedback_phase_offset, feedback_phase_last_reference;
static volatile uint32_t feedback_reference_cycle;
static volatile uint16_t anchor_sequence;
static uint32_t health_reference;
static volatile bool anchor_valid;
volatile uint32_t g_feedback_phase_references, g_feedback_phase_enqueued;
volatile uint32_t g_feedback_wire_ok, g_feedback_wire_failed, g_feedback_wire_timeout;

static enum { CAN_INIT_IDLE, CAN_INIT_ENTER, CAN_INIT_LEAVE } init_phase;
static uint32_t init_started_cycles;

/* Only the CAN IRQs share these registers and queues with foreground code.
 * Let ADC interrupts preempt CAN register access. BASEPRI_MAX
 * preserves any stricter caller mask; PRIMASK is never changed here. */
static inline uint32_t can_enter_critical(void)
{
    const uint32_t previous = __get_BASEPRI();
    __set_BASEPRI_MAX(CAN_IRQ_PRIORITY << (8u - __NVIC_PRIO_BITS));
    __DSB();
    __ISB();
    return previous;
}

static inline void can_exit_critical(uint32_t previous)
{
    __DMB();
    __set_BASEPRI(previous);
}

static BoardCanInitResult init_failed(void)
{
    CAN0->INTEN = 0u;
    CAN0->CTL |= CAN_CTL_IWMOD;
    NVIC_DisableIRQ(CAN0_RX0_IRQn);
    NVIC_DisableIRQ(CAN0_RX1_IRQn);
    NVIC_DisableIRQ(CAN0_EWMC_IRQn);
    status.initialized = false;
    init_phase = CAN_INIT_IDLE;
    return BOARD_CAN_INIT_FAILED;
}

/* Caller holds the short BSP critical section or is a CAN ISR. The two CAN
 * interrupt vectors use equal preemption priority and cannot nest each other.
 */
static void refresh_status(void)
{
    uint32_t esr = CAN0->ERR;
    uint32_t tsr = CAN0->TSTAT;
    uint32_t now = Board_CycleCount();
    bool bus_off = (esr & CAN_ERR_BOERR) != 0u;
    if (bus_off && !status.bus_off) {
        ++status.bus_off_count;
        App_NotifyCanTransportFault();
    }
    status.bus_off = bus_off;
    status.error_passive = (esr & CAN_ERR_PERR) != 0u;
    status.tx_error_count = (uint8_t)(esr >> 16);
    status.rx_error_count = (uint8_t)(esr >> 24);
    uint8_t lec = (uint8_t)((esr >> 4) & 7u);
    if (lec != 0u && lec != 7u) status.last_error_code = lec;

    for (unsigned mailbox = 0u; mailbox < 3u; ++mailbox) {
        uint8_t bit = (uint8_t)(1u << mailbox);
        uint32_t shift = mailbox * 8u;
        uint32_t completed = CAN_TSTAT_MTF0 << shift;
        if ((tsr & completed) != 0u) {
            if ((tx_pending & bit) != 0u) {
                const bool ok = (tsr & (CAN_TSTAT_MTFNERR0 << shift)) != 0u;
                if (ok) ++status.tx_count;
                else ++status.tx_dropped;
                if ((tx_fast & bit) != 0u) {
                    if (ok) ++g_feedback_wire_ok;
                    else ++g_feedback_wire_failed;
                }
            }
            tx_pending = (uint8_t)(tx_pending & (uint8_t)~bit);
            tx_aborting = (uint8_t)(tx_aborting & (uint8_t)~bit);
            tx_fast = (uint8_t)(tx_fast & (uint8_t)~bit);
            CAN0->TSTAT = completed; /* W1C clears RQCP and its completion flags. */
        }
        if ((tx_pending & bit) != 0u && (tx_aborting & bit) == 0u) {
            bool expired = (uint32_t)(now - tx_started_cycles[mailbox]) >= tx_lifetime_cycles[mailbox];
            if (bus_off || expired) {
                if (expired) {
                    ++status.tx_timeout_count;
                    if ((tx_fast & bit) != 0u) ++g_feedback_wire_timeout;
                }
                tx_aborting = (uint8_t)(tx_aborting | bit);
                /* Never let an old ACK/telemetry frame survive bus recovery.
                 * Completion/abort is accounted once through RQCP above. */
                CAN0->TSTAT = CAN_TSTAT_MST0 << shift;
            }
        }
    }
}

static void record_fifo_flags(void)
{
    uint32_t flags = CAN0->RFIFO0;
    if ((flags & CAN_RFF) != 0u) {
        ++status.rx_fifo_full_count;
        CAN0->RFIFO0 = CAN_RFF;
    }
    if ((flags & CAN_RFO) != 0u) {
        ++status.rx_fifo_overrun_count;
        App_NotifyCanTransportFault();
        ++status.rx_dropped; /* At least one frame was lost per overrun event. */
        CAN0->RFIFO0 = CAN_RFO;
    }
}

static BoardCanInitResult init_start(void)
{
    BoardCan_LoadNodeId();
    if (SystemCoreClock != BOARD_CORE_HZ || (RCU->CFG0 & (7u<<8)) != (4u<<8))
        return BOARD_CAN_INIT_FAILED;
    RCU->APB2EN |= BIT(2)|BIT(0);
    if (MMIO(0x40010004) & (3u<<13)) return BOARD_CAN_INIT_FAILED;
    RCU->APB1EN |= BIT(25);
    RCU->APB1RST |= BIT(25);
    RCU->APB1RST &= ~BIT(25);
    GPIOA->BOP = CAN_TX_PIN;
    GPIOA->CTL1 = (GPIOA->CTL1 & ~((0xfu << 12) | (0xfu << 16))) |
                  (0x4u << 12) | (0xbu << 16);
    status = (BoardCanStatus){0};
    rx_head = rx_tail = tx_pending = tx_aborting = tx_fast = 0u;
    estop_rx_head = estop_rx_tail = 0u;
    feedback_phase = (FastFeedbackPhase){0};
    anchor_valid=false;
    health_reference=0;
    feedback_phase_offset = FastFeedbackPhase_OffsetUs(BoardCan_GetNodeId()) * FAST_PHASE_CYCLES_PER_US;
    feedback_phase_last_reference = g_feedback_phase_references = g_feedback_phase_enqueued = 0u;
    g_feedback_wire_ok = g_feedback_wire_failed = g_feedback_wire_timeout = 0u;

    /* Locked RX FIFO drops the newest frame instead of overwriting old frames.
     * NART=0 permits arbitration retry: several nodes publish at the same
     * instant, so losing arbitration is normal, not a reason to discard data.
     * Retries remain bounded by the per-mailbox software expiry and bus-off
     * abort above (FAST 0.75-2 ms; all other frames at most 20 ms). */
    CAN0->CTL = CAN_CTL_IWMOD | CAN_CTL_ABOR |
                 CAN_CTL_RFOD | CAN_CTL_TFO;
    init_started_cycles = Board_CycleCount();
    init_phase = CAN_INIT_ENTER;
    return BOARD_CAN_INIT_PENDING;
}

static void init_configure(void)
{
    CAN0->BT=GD_BT;
    CAN0->FDCTL=CAN_FD_ENABLE ? GD_FDCTL : 0u;
    if (CAN_FD_ENABLE) {
        CAN0->DBT=GD_DBT;
        CAN0->FDTDC=GD_TDCO;
    }
    /* One 32-bit LIST bank has TWO complete identifiers. Standard IDs occupy
     * bits 31:21, with IDE=0 and RTR=0 included in each exact comparison.
     * This rejects extended frames sharing the standard prefix and all RTRs.
     */
    CAN0->FCTL = (14u<<8)|CAN_FCTL_FLD;
    CAN0->FW = 0u;
    CAN0->FMCFG = 7u;
    CAN0->FSCFG = 7u;
    CAN0->FAFIFO = 4u; /* Commands use FIFO0, the timing reference uses FIFO1. */
    CAN0->filter[0].DATA0 = (0x200u + BoardCan_GetNodeId()) << 21;
    CAN0->filter[0].DATA1 = CAN_ESTOP_ID << 21;
    CAN0->filter[1].DATA0 = (CAN_FD_ENABLE ? GD_COMMAND_ID : GROUP_CURRENT_BASE) << 21;
    CAN0->filter[1].DATA1 = (CAN_FD_ENABLE ? GD_COMMAND_ID : GROUP_CURRENT_BASE + 1u) << 21;
    CAN0->filter[2].DATA0 = (COMPACT_FAST_BASE + 1u) << 21;
    CAN0->filter[2].DATA1 = CAN0->filter[2].DATA0;
    CAN0->FW = !CAN_COMPACT_FEEDBACK ? 1u : (!CAN_FD_ENABLE && feedback_phase_offset != 0u ? 7u : 3u);
    CAN0->FCTL &= ~CAN_FCTL_FLD;
    CAN0->TSTAT = CAN_TSTAT_MTF0 | CAN_TSTAT_MTF1 | CAN_TSTAT_MTF2;
    CAN0->RFIFO0 = CAN_RFF | CAN_RFO;
    CAN0->RFIFO1 = CAN_RFF | CAN_RFO;
    CAN0->STAT = CAN_STAT_ERRIF;
    CAN0->CTL &= ~CAN_CTL_IWMOD;
    init_started_cycles = Board_CycleCount();
    init_phase = CAN_INIT_LEAVE;
}

BoardCanInitResult BoardCan_InitStep(void)
{
    if (status.initialized) return BOARD_CAN_INIT_READY;
    if (init_phase == CAN_INIT_IDLE) return init_start();

    const bool inak = (CAN0->STAT & CAN_STAT_IWS) != 0u;
    if (inak != (init_phase == CAN_INIT_ENTER)) {
        return (uint32_t)(Board_CycleCount() - init_started_cycles) >= CAN_INIT_TIMEOUT_CYCLES ?
            init_failed() : BOARD_CAN_INIT_PENDING;
    }
    if (init_phase == CAN_INIT_ENTER) {
        init_configure();
        return BOARD_CAN_INIT_PENDING;
    }

    init_phase = CAN_INIT_IDLE;
    status.initialized = true;
    NVIC_SetPriority(CAN0_RX0_IRQn, CAN_IRQ_PRIORITY);
    NVIC_SetPriority(CAN0_RX1_IRQn, CAN_IRQ_PRIORITY);
    NVIC_SetPriority(CAN0_EWMC_IRQn, CAN_IRQ_PRIORITY);
    NVIC_ClearPendingIRQ(CAN0_RX0_IRQn);
    NVIC_ClearPendingIRQ(CAN0_RX1_IRQn);
    NVIC_ClearPendingIRQ(CAN0_EWMC_IRQn);
    CAN0->INTEN = BIT(1)|BIT(2)|BIT(3)|BIT(8)|BIT(9)|BIT(10)|BIT(15);
    NVIC_EnableIRQ(CAN0_RX0_IRQn);
    if (!CAN_FD_ENABLE && feedback_phase_offset != 0u) {
        CAN0->INTEN |= BIT(4);
        NVIC_EnableIRQ(CAN0_RX1_IRQn);
    }
    NVIC_EnableIRQ(CAN0_EWMC_IRQn);
    return BOARD_CAN_INIT_READY;
}

bool BoardCan_Read(BoardCanFrame *frame)
{
    if (frame == NULL) return false;
    uint32_t key = can_enter_critical();
    if (rx_tail == rx_head) {
        can_exit_critical(key);
        return false;
    }
    *frame = rx_queue[rx_tail];
    rx_tail = (uint8_t)((rx_tail + 1u) & (CAN_RX_SIZE - 1u));
    can_exit_critical(key);
    return true;
}

bool BoardCan_FastDue(bool local_due)
{
    if (!feedback_phase_offset || !status.initialized) return local_due;
    const uint32_t key = can_enter_critical();
    if (CAN_FD_ENABLE && anchor_valid &&
        Board_CycleCount()-feedback_reference_cycle >= BOARD_CORE_HZ/10u) anchor_valid=false;
    if (feedback_phase_last_reference != g_feedback_phase_references) {
        feedback_phase_last_reference = g_feedback_phase_references;
        FastFeedbackPhase_Observe(&feedback_phase, feedback_reference_cycle,
                                  feedback_phase_offset);
    }
    const bool ready = FastFeedbackPhase_Ready(&feedback_phase, Board_CycleCount());
    const bool due = feedback_phase.locked ? ready : local_due;
    can_exit_critical(key);
    return due;
}

bool BoardCan_Send(const BoardCanFrame *frame)
{
    uint32_t key = can_enter_critical();
    if (!status.initialized || frame == NULL || frame->dlc > 8u ||
        frame->id > (frame->extended ? 0x1fffffffu : 0x7ffu)) {
        ++status.tx_dropped;
        can_exit_critical(key);
        return false;
    }
    const bool fast = frame->id == (CAN_COMPACT_FEEDBACK ? COMPACT_FAST_BASE : 0x700u) + BoardCan_GetNodeId();
    /* One Classic health packet in the tail of the H7 period, once per
     * eight broadcasts per node. Never hold up a command ACK or ESTOP. */
    const unsigned base=frame->id-BoardCan_GetNodeId();
    const bool background=CAN_FD_ENABLE && feedback_phase_offset && anchor_valid &&
        (base==0x180u || base==0x280u || base==0x580u);
    if (background) {
        const uint32_t age=Board_CycleCount()-feedback_reference_cycle;
        if (age<3u*BOARD_CORE_HZ/1000u && (health_reference==g_feedback_phase_references ||
             (anchor_sequence & 7u)!=BoardCan_GetNodeId() ||
             age<600u*FAST_PHASE_CYCLES_PER_US || age>665u*FAST_PHASE_CYCLES_PER_US)) {
            can_exit_critical(key);
            return false;
        }
    }
    if (fast && feedback_phase_offset && !BoardCan_FastDue(true)) {
        can_exit_critical(key);
        return false;
    }
    refresh_status();
    uint32_t free_mailboxes = CAN0->TSTAT & (CAN_TSTAT_TME0 | CAN_TSTAT_TME1 | CAN_TSTAT_TME2);
    unsigned mailbox = 3u;
    for (unsigned candidate = 0u; candidate < 3u; ++candidate) {
        uint8_t bit = (uint8_t)(1u << candidate);
        /* CAN hardware keeps running inside the CPU critical section. A TX
         * may complete AFTER refresh_status took its TSR snapshot: do not
         * reuse that mailbox until the old completion has been accounted. */
        if ((free_mailboxes & (CAN_TSTAT_TME0 << candidate)) != 0u &&
            ((tx_pending | tx_aborting) & bit) == 0u) {
            mailbox = candidate;
            break;
        }
    }
    if (status.bus_off || mailbox == 3u) {
        ++status.tx_dropped;
        can_exit_critical(key);
        return false;
    }
    GdMailbox *target = &CAN0->TX[mailbox];
    uint32_t identifier = frame->extended ?
        ((frame->id << 3) | CAN_FF) : (frame->id << 21);
    if (frame->remote) identifier |= CAN_FT;
    target->ID = identifier;
    const bool fd=CAN_FD_ENABLE && fast;
    target->PROP = frame->dlc | (fd ? CAN_FDF|(CAN_FD_BRS ? CAN_BRS : 0u) : 0u);
    uint32_t low = 0u, high = 0u;
    for (unsigned i = 0u; i < 4u; ++i) {
        if (i < frame->dlc) low |= (uint32_t)frame->data[i] << (i * 8u);
        if (i + 4u < frame->dlc) high |= (uint32_t)frame->data[i + 4u] << (i * 8u);
    }
    if (fd) {
        GD_WRITE_FD(target,low);
        GD_WRITE_FD(target,high);
    } else {
        target->DATA0=low;
        target->DATA1=high;
    }
    tx_started_cycles[mailbox] = Board_CycleCount();
    const uint32_t fast_lifetime_us = feedback_phase_offset != 0u ?
        CAN_PHASE_FAST_TX_US : CAN_FAST_FEEDBACK_PERIOD_US;
    tx_lifetime_cycles[mailbox] = FAST_PHASE_CYCLES_PER_US *
        (fast ? fast_lifetime_us : CAN_TX_TIMEOUT_MS * 1000u);
    if (fast) tx_fast = (uint8_t)(tx_fast | (uint8_t)(1u << mailbox));
    tx_pending = (uint8_t)(tx_pending | (uint8_t)(1u << mailbox));
    tx_aborting = (uint8_t)(tx_aborting & (uint8_t)~(1u << mailbox));
    __DMB();
    target->ID = identifier | CAN_TEN;
    if (background) health_reference=g_feedback_phase_references;
    if (fast && feedback_phase.locked) {
        FastFeedbackPhase_Sent(&feedback_phase, tx_started_cycles[mailbox]);
        ++g_feedback_phase_enqueued;
    }
    can_exit_critical(key);
    return true;
}

bool BoardCan_SendConfigurationReply(const BoardCanFrame *frame, uint32_t timeout_cycles)
{
    uint8_t previous = tx_pending;
    uint8_t added;
    unsigned mailbox;
    uint32_t start = Board_CycleCount();
    /* No interrupts or producers run in this terminal maintenance path. */
    refresh_status();
    previous = tx_pending;
    if (!BoardCan_Send(frame)) return false;
    added = (uint8_t)(tx_pending & (uint8_t)~previous);
    for (mailbox = 0u; mailbox < 3u; ++mailbox)
        if ((added & (1u << mailbox)) != 0u) break;
    if (mailbox == 3u) return false;
    do {
        uint32_t tsr = CAN0->TSTAT;
        if ((tsr & (CAN_TSTAT_MTF0 << (mailbox * 8u))) != 0u) {
            bool ok = (tsr & (CAN_TSTAT_MTFNERR0 << (mailbox * 8u))) != 0u;
            refresh_status();
            return ok;
        }
    } while ((uint32_t)(Board_CycleCount() - start) < timeout_cycles);
    CAN0->TSTAT = CAN_TSTAT_MST0 << (mailbox * 8u);
    return false;
}

static BoardCanFrame read_classic_frame(uint32_t identifier, uint32_t length)
{
    const uint32_t low = CAN0->RX[0].DATA0;
    const uint32_t high = CAN0->RX[0].DATA1;
    BoardCanFrame frame = {
        .received_ms = Board_Millis(),
        .extended = (identifier & CAN_FF) != 0u,
        .remote = (identifier & CAN_FT) != 0u,
        .dlc = (uint8_t)length
    };
    frame.id = frame.extended ? (identifier >> 3) & 0x1fffffffu : identifier >> 21;
    for (unsigned i = 0u; i < 4u; ++i) {
        frame.data[i] = (uint8_t)(low >> (i * 8u));
        frame.data[i + 4u] = (uint8_t)(high >> (i * 8u));
    }
    return frame;
}

/* Called by the RX ISR and by FIFO discard with CAN interrupts masked. */
static bool receive_emergency_stop(const BoardCanFrame *frame)
{
    if (frame->extended || frame->remote || frame->dlc != 8u ||
        (frame->id != CAN_ESTOP_ID && frame->id != CAN_PROTOCOL_COMMAND_BASE_ID + BoardCan_GetNodeId()) ||
        frame->data[0] != CAN_PROTOCOL_MAGIC || frame->data[1] != CAN_OPCODE_ESTOP ||
        frame->data[3] != 0u || frame->data[4] != 0u || frame->data[5] != 0u ||
        frame->data[6] != 0u || frame->data[7] != 0u) {
        return false;
    }
    App_LatchEmergencyStop();
    const uint8_t next = (uint8_t)((estop_rx_head + 1u) % CAN_ESTOP_RX_SIZE);
    if (next != estop_rx_tail) {
        estop_rx_queue[estop_rx_head] = (BoardCanEmergencyStop){frame->received_ms, frame->data[2]};
        estop_rx_head = next;
    } else {
        /* EN is already low. Only the record needed for the ACK was lost. */
        ++status.rx_dropped;
    }
    return true;
}

bool BoardCan_PeekEmergencyStop(BoardCanEmergencyStop *request)
{
    const uint32_t key = can_enter_critical();
    const bool available = estop_rx_tail != estop_rx_head;
    if (available) *request = estop_rx_queue[estop_rx_tail];
    can_exit_critical(key);
    return available;
}

void BoardCan_ReleaseEmergencyStop(void)
{
    const uint32_t key = can_enter_critical();
    if (estop_rx_tail != estop_rx_head) {
        estop_rx_tail = (uint8_t)((estop_rx_tail + 1u) % CAN_ESTOP_RX_SIZE);
    }
    can_exit_critical(key);
}

void BoardCan_DiscardRx(void)
{
    uint32_t key = can_enter_critical();
    rx_tail = rx_head;
    anchor_valid = false;
    if (status.initialized) {
        record_fifo_flags();
        /* Bounded even under continuous traffic. Newly arriving frames after
         * the flush carry their own receive time and are new protocol input. */
        for (unsigned i = 0u; i < 3u && (CAN0->RFIFO0 & CAN_RFL) != 0u; ++i) {
            const uint32_t prop = CAN0->RX[0].PROP;
            if (!(prop & CAN_FDF)) {
                const BoardCanFrame frame = read_classic_frame(CAN0->RX[0].ID, prop & 15u);
                (void)receive_emergency_stop(&frame);
            }
            CAN0->RFIFO0 = CAN_RFD;
            ++status.rx_count;
        }
    }
    can_exit_critical(key);
}

BoardCanStatus BoardCan_GetStatus(void)
{
    uint32_t key = can_enter_critical();
    if (status.initialized) refresh_status();
    BoardCanStatus result = status;
    can_exit_critical(key);
    return result;
}

void CAN0_RX0_IRQHandler(void)
{
    if (!status.initialized) return;
    const uint32_t first_entry=Board_CycleCount();
    record_fifo_flags();
    /* FIFO depth is three. Never let a busy bus create an unbounded ISR. */
    for (unsigned n = 0u; n < 3u && (CAN0->RFIFO0 & CAN_RFL) != 0u; ++n) {
        const uint32_t entry=n ? Board_CycleCount() : first_entry;
        uint32_t identifier = CAN0->RX[0].ID;
        uint32_t prop=CAN0->RX[0].PROP;
        uint32_t length=prop & 15u;
        if (prop & CAN_FDF) {
            uint32_t raw[16];
            static const uint8_t bytes[16]={0,1,2,3,4,5,6,7,8,12,16,20,24,32,48,64};
            for (unsigned i=0;i<(bytes[length]+3u)/4u;++i) raw[i]=GD_READ_FD(&CAN0->RX[0]);
            CAN0->RFIFO0=CAN_RFD;
            ++status.rx_count;
            GdCommand cmd;
            if (!CAN_FD_ENABLE || identifier!=(GD_COMMAND_ID<<21) ||
                !!(prop & CAN_BRS)!=CAN_FD_BRS ||
                !GdCommand_Unpack(&cmd,(const uint8_t *)raw,bytes[length])) {
                ++status.rx_dropped;
                if ((identifier>>21)==CAN_ESTOP_ID) App_NotifyCanTransportFault();
                continue;
            }
            unsigned delta=GroupCurrent_Delta(cmd.seq,anchor_sequence);
            if (anchor_valid && entry-feedback_reference_cycle<BOARD_CORE_HZ/10u &&
                (!delta || delta>=16384u)) {++status.rx_dropped;continue;}
            anchor_valid=true;
            anchor_sequence=cmd.seq;
            feedback_reference_cycle=entry;
            ++g_feedback_phase_references;
            const unsigned node=BoardCan_GetNodeId();
            uint8_t group_data[8];
            const unsigned group=GdCommand_Group(group_data,&cmd,node);
            if (group && rx_head==rx_tail && !status.bus_off && !(CAN0->ERR & CAN_ERR_BOERR) &&
                !(BoardCan_GetNodeInfo().flags & BOARD_NODE_STORAGE_ERROR))
                App_ReceiveGroup(node,group,group_data,8,Board_Millis());
            continue;
        }
        const BoardCanFrame frame = read_classic_frame(identifier, length);
        CAN0->RFIFO0 = CAN_RFD;
        ++status.rx_count;
        if (receive_emergency_stop(&frame)) continue;
        if (!CAN_FD_ENABLE && !frame.extended && !frame.remote &&
            (frame.id==GROUP_CURRENT_BASE || frame.id==GROUP_CURRENT_BASE+1u)) {
            if (rx_head==rx_tail && !status.bus_off &&
                !(BoardCan_GetNodeInfo().flags & BOARD_NODE_STORAGE_ERROR))
                App_ReceiveGroup(BoardCan_GetNodeId(),frame.id,frame.data,length,frame.received_ms);
            continue;
        }
        uint8_t next = (uint8_t)((rx_head + 1u) & (CAN_RX_SIZE - 1u));
        if (frame.extended || frame.remote || length > 8u ||
            (frame.id != 0x200u + BoardCan_GetNodeId() && frame.id != CAN_ESTOP_ID &&
             (CAN_FD_ENABLE || (frame.id != GROUP_CURRENT_BASE && frame.id != GROUP_CURRENT_BASE + 1u))) || next == rx_tail) {
            ++status.rx_dropped;
            App_NotifyCanTransportFault();
        } else {
            rx_queue[rx_head] = frame;
            __DMB();
            rx_head = next;
        }
    }
    record_fifo_flags();
}

void CAN0_EWMC_IRQHandler(void)
{
    if (!status.initialized) return;
    refresh_status(); /* Bus-off immediately requests abort of ALL pending TX. */
    CAN0->STAT = CAN_STAT_ERRIF;
}

void CAN0_RX1_IRQHandler(void)
{
    const uint32_t entry_cycle = Board_CycleCount();
    /* Only the standard, non-remote ID 1 feedback matches this filter. */
    for (unsigned n = 0u; n < 3u && (CAN0->RFIFO1 & CAN_RFL) != 0u; ++n) {
        if ((CAN0->RX[1].PROP & 0xfu) == (CAN_COMPACT_STATUS_BYTE ? 8u : 7u)) {
            feedback_reference_cycle = entry_cycle;
            ++g_feedback_phase_references;
        }
        CAN0->RFIFO1 = CAN_RFD;
    }
    CAN0->RFIFO1 = CAN_RFF | CAN_RFO;
}
