#ifndef COMPACT_FAST_H
#define COMPACT_FAST_H
#include <stdint.h>

#define COMPACT_FAST_BASE 0x740u
#define COMPACT_FAST_INVALID_SPEED (-16384)

typedef struct {
    uint16_t angle;
    int16_t speed, iq;
    uint8_t sequence;
} CompactFast;

static inline void CompactFast_Pack(uint8_t *d, CompactFast s)
{
    const uint32_t lo = (s.angle & 4095u) |
        (((uint32_t)s.speed & 32767u) << 12) |
        (((uint32_t)s.iq & 8191u) << 27);
    d[0] = (uint8_t)lo;
    d[1] = (uint8_t)(lo >> 8);
    d[2] = (uint8_t)(lo >> 16);
    d[3] = (uint8_t)(lo >> 24);
    d[4] = (uint8_t)(((uint32_t)s.iq & 8191u) >> 5);
    d[5] = s.sequence;
}

static inline CompactFast CompactFast_Unpack(const uint8_t *d)
{
    const uint32_t lo = (uint32_t)d[0] | ((uint32_t)d[1] << 8) |
        ((uint32_t)d[2] << 16) | ((uint32_t)d[3] << 24);
    const uint32_t speed = (lo >> 12) & 32767u;
    const uint32_t iq = (lo >> 27) | ((uint32_t)d[4] << 5);
    const CompactFast s = {
        (uint16_t)(lo & 4095u),
        (int16_t)((int32_t)speed - ((speed & 16384u) ? 32768 : 0)),
        (int16_t)((int32_t)iq - ((iq & 4096u) ? 8192 : 0)), d[5]
    };
    return s;
}
#endif
