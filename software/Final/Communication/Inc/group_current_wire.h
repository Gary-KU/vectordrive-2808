#ifndef GROUP_CURRENT_WIRE_H
#define GROUP_CURRENT_WIRE_H

#include <stdint.h>

/* Standard CAN, DLC 8, signed mA in three little-endian 16-bit slots.
 * Command bytes 6..7 hold a 15-bit sequence. FAST byte 6 echoes its
 * low seven bits plus an applied-valid flag. The H7 timeout is much shorter
 * than the 128-cycle wrap of the echo.
 * The INT16_MIN slot means no command for that node. */
#define GROUP_CURRENT_BASE 0x090u
#define GROUP_CURRENT_SEQUENCE_MASK 0x7fffu
#define GROUP_CURRENT_APPLIED 0x80u
#define GROUP_CURRENT_ECHO_MASK 0x7fu
#define GROUP_CURRENT_SKIP 0x8000u

static inline unsigned GroupCurrent_Node(unsigned group, unsigned index)
{
    return 1u + 4u * group + index;
}

static inline uint16_t GroupCurrent_Get(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

static inline void GroupCurrent_Put(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
}

static inline unsigned GroupCurrent_Delta(uint16_t newer, uint16_t older)
{
    return (newer - (unsigned)older) & GROUP_CURRENT_SEQUENCE_MASK;
}

#endif
