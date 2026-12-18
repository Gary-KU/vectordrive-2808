#ifndef FAST_FEEDBACK_PHASE_H
#define FAST_FEEDBACK_PHASE_H

#include "board_config.h"
#include "can_config.h"
#include <stdbool.h>
#include <stdint.h>

#define FAST_PHASE_CYCLES_PER_US (BOARD_CORE_HZ / 1000000u)
#define FAST_PHASE_PERIOD (CAN_FAST_FEEDBACK_PERIOD_US * FAST_PHASE_CYCLES_PER_US)
#define FAST_PHASE_HOLD ((CAN_FD_ENABLE ? 3u : 32u) * FAST_PHASE_PERIOD)
#define FAST_PHASE_DEADBAND (12 * (int32_t)FAST_PHASE_CYCLES_PER_US)
#define FAST_PHASE_STEP (2 * (int32_t)FAST_PHASE_CYCLES_PER_US)

typedef struct {
    uint32_t reference_cycle;
    uint32_t next_cycle;
    bool locked;
} FastFeedbackPhase;

/* Offset after ID 1 EOF, reserving the beginning for two control frames. */
static inline uint32_t FastFeedbackPhase_OffsetUs(uint8_t node)
{
    if (CAN_FD_ENABLE) {
        if (!node || node==4u || node>7u) return 0u;
        return 70u + 90u * (node-1u-(node>4u));
    }
    if (CAN_BITRATE != 1000000u || CAN_FAST_FEEDBACK_PERIOD_US != 2000u ||
        !CAN_COMPACT_FEEDBACK) return 0u;
    switch (node) {
    case 2u: return 340u;
    case 3u: return 610u;
    case 5u: return 880u;
    case 6u: return 1150u;
    case 7u: return 1420u;
    default: return 0u;
    }
}

static inline void FastFeedbackPhase_Observe(FastFeedbackPhase *phase,
                                            uint32_t reference, uint32_t offset)
{
    const uint32_t target = reference + offset;
    if (CAN_FD_ENABLE) {
        /* Track H7 EOF. At 500 Hz ignore alternate 1 kHz anchors. */
        if (phase->locked && reference-phase->reference_cycle < FAST_PHASE_PERIOD*3u/4u) return;
        phase->next_cycle=target;
        phase->locked=true;
    } else if (!phase->locked || (uint32_t)(reference - phase->reference_cycle) >= FAST_PHASE_HOLD) {
        phase->next_cycle = target;
        phase->locked = true;
    } else {
        /* ADC retains interrupt priority. Limit the phase correction so a
         * delayed reference IRQ cannot abruptly move a transmission slot. */
        const int32_t half_period = (int32_t)(FAST_PHASE_PERIOD / 2u);
        int32_t error = (int32_t)(target - phase->next_cycle) % (int32_t)FAST_PHASE_PERIOD;
        if (error > half_period) error -= (int32_t)FAST_PHASE_PERIOD;
        if (error < -half_period) error += (int32_t)FAST_PHASE_PERIOD;
        if (error > FAST_PHASE_DEADBAND) phase->next_cycle += (uint32_t)FAST_PHASE_STEP;
        if (error < -FAST_PHASE_DEADBAND) phase->next_cycle -= (uint32_t)FAST_PHASE_STEP;
    }
    phase->reference_cycle = reference;
}

static inline bool FastFeedbackPhase_Ready(FastFeedbackPhase *phase, uint32_t now)
{
    if (!phase->locked) return true;
    if ((uint32_t)(now - phase->reference_cycle) >= FAST_PHASE_HOLD) {
        phase->locked = false;
        return true;
    }
    return (int32_t)(now - phase->next_cycle) >= 0;
}

static inline void FastFeedbackPhase_Sent(FastFeedbackPhase *phase, uint32_t now)
{
    /* A late sample is still eligible. Advance past elapsed slots only after
     * handing a frame to CAN0, so an empty slot never suppresses a new sample. */
    const uint32_t elapsed = now - phase->next_cycle;
    phase->next_cycle += elapsed - elapsed % FAST_PHASE_PERIOD + FAST_PHASE_PERIOD;
}

#endif
