#ifndef CURRENT_SLOT_H
#define CURRENT_SLOT_H
#include "group_current_wire.h"
#include "can_config.h"
#include "motor_profile.h"
#include <stdbool.h>

/* The writer holds a short IRQ mask for the complete publish. No stale
 * frame, sentinel, other group or duplicate may renew the watchdog. */
typedef struct {
    uint32_t epoch, received_ms;
    int32_t ma;
    uint16_t seq;
    uint8_t armed, valid, echo;
} CurrentSlot;

static inline bool CurrentSlot_Accept(volatile CurrentSlot *s, unsigned node,
    uint32_t id, const uint8_t data[8], unsigned dlc, uint32_t now,
    uint32_t epoch, int32_t limit_ma)
{
    if (!s->armed || s->epoch!=epoch || dlc!=8 || id<GROUP_CURRENT_BASE ||
        id>GROUP_CURRENT_BASE+1u) return false;
    unsigned field=node-GroupCurrent_Node(id-GROUP_CURRENT_BASE,0);
    if (field>=3) return false;
    uint16_t raw=GroupCurrent_Get(data+field*2u), seq=GroupCurrent_Get(data+6);
    int32_t ma=(int32_t)raw-(raw>=32768u ? 65536 : 0);
    if (seq>GROUP_CURRENT_SEQUENCE_MASK || raw==GROUP_CURRENT_SKIP ||
        ma>limit_ma || ma< -limit_ma || ma>(int32_t)MOTOR_IQ_REQUEST_MAX_MA ||
        ma< -(int32_t)MOTOR_IQ_REQUEST_MAX_MA) return false;
    if (s->valid) {
        unsigned delta=GroupCurrent_Delta(seq,s->seq);
        if (!delta || delta>=0x4000u || now-s->received_ms>=CAN_MOTION_TIMEOUT_MS)
            return false;
    }
    s->ma=ma; s->seq=seq; s->received_ms=now; s->valid=1;
    return true;
}
#endif
