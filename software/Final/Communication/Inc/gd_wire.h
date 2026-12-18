#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "group_current_wire.h"
#define GD_COMMAND_ID 0x092u
#define GD_COMMAND_BYTES 20u
typedef struct {uint16_t seq; uint8_t mask; int16_t ma[6];} GdCommand;

static inline bool GdCommand_Valid(const GdCommand *cmd)
{
    if (cmd->seq > 32767u || (cmd->mask & ~0x77u)) return false;
    for (unsigned i=0; i<6; ++i) {
        int limit=(i%3u==2u)?2500:2300;
        if (cmd->ma[i] < -limit || cmd->ma[i] > limit) return false;
    }
    return true;
}
static inline bool GdCommand_Pack(uint8_t d[GD_COMMAND_BYTES], const GdCommand *cmd)
{
    if (!GdCommand_Valid(cmd)) return false;
    d[0]='G'; d[1]='D'; d[2]='C'; d[3]='1';
    GroupCurrent_Put(d+4,cmd->seq);
    d[6]=cmd->mask; d[7]=0;
    for (unsigned i=0;i<6;++i) GroupCurrent_Put(d+8+2*i,(uint16_t)cmd->ma[i]);
    return true;
}
static inline bool GdCommand_Unpack(GdCommand *cmd,const uint8_t *d,unsigned length)
{
    if (length!=GD_COMMAND_BYTES || d[0]!='G'||d[1]!='D'||d[2]!='C'||d[3]!='1'||d[7]) return false;
    cmd->seq=GroupCurrent_Get(d+4);
    cmd->mask=d[6];
    for (unsigned i=0;i<6;++i) cmd->ma[i]=(int16_t)GroupCurrent_Get(d+8+2*i);
    return GdCommand_Valid(cmd);
}
/* Reuse the A1 epoch, enable, limits and sequence validator with a local
 * three-slot view. No second wire frame or main-loop dispatch. */
static inline unsigned GdCommand_Group(uint8_t g[8],const GdCommand *cmd,unsigned node)
{
    if (!node || node>7 || node==4) return 0;
    unsigned bank=(node-1)/4;
    for (unsigned i=0;i<3;++i)
        GroupCurrent_Put(g+2*i,(cmd->mask & (1u<<(4*bank+i))) ?
            (uint16_t)cmd->ma[3*bank+i] : GROUP_CURRENT_SKIP);
    GroupCurrent_Put(g+6,cmd->seq);
    return GROUP_CURRENT_BASE+bank;
}
