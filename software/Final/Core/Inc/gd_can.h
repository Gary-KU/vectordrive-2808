#pragma once
#include "gd32c103.h"
#include <stddef.h>
/* GD32C10x UM rev 2.0 section 21.4. FD data uses a streaming port. */
typedef struct {Reg ID,PROP,DATA0,DATA1;} GdMailbox;
typedef struct {Reg DATA0,DATA1;} GdFilter;
typedef struct {
    Reg CTL,STAT,TSTAT,RFIFO0,RFIFO1,INTEN,ERR,BT,FDCTL,FDSTAT,FDTDC,DBT;
    Reg pad[(0x180-0x30)/4];
    GdMailbox TX[3],RX[2];
    Reg pad2[(0x200-0x1d0)/4];
    Reg FCTL,FMCFG,resA,FSCFG,resB,FAFIFO,resC,FW;
    Reg gap[8];
    GdFilter filter[28];
} GdCan;
#define CAN0 DEV(GdCan,0x40006400u)
_Static_assert(offsetof(GdCan,FDCTL)==0x20 && offsetof(GdCan,FDTDC)==0x28 &&
               offsetof(GdCan,DBT)==0x2c && offsetof(GdCan,TX[2].DATA0)==0x1a8 &&
               offsetof(GdCan,RX[0].DATA0)==0x1b8 && offsetof(GdCan,filter)==0x240,"CAN0 map");
#define CAN_CTL_IWMOD BIT(0)
#define CAN_CTL_ABOR BIT(6)
#define CAN_CTL_RFOD BIT(3)
#define CAN_CTL_TFO BIT(2)
#define CAN_STAT_ERRIF BIT(2)
#define CAN_STAT_IWS BIT(0)
#define CAN_TSTAT_MTF0 BIT(0)
#define CAN_TSTAT_MTF1 BIT(8)
#define CAN_TSTAT_MTF2 BIT(16)
#define CAN_TSTAT_MTFNERR0 BIT(1)
#define CAN_TSTAT_MST0 BIT(7)
#define CAN_TSTAT_TME0 BIT(26)
#define CAN_TSTAT_TME1 BIT(27)
#define CAN_TSTAT_TME2 BIT(28)
#define CAN_RFF BIT(3)
#define CAN_RFO BIT(4)
#define CAN_RFL 3u
#define CAN_RFD BIT(5)
#define CAN_FF BIT(2)
#define CAN_FT BIT(1)
#define CAN_TEN BIT(0)
#define CAN_FDF BIT(7)
#define CAN_BRS BIT(5)
#define CAN_ERR_BOERR BIT(2)
#define CAN_ERR_PERR BIT(1)
#define CAN_FCTL_FLD BIT(0)
#define GD_BT ((1u<<24)|(3u<<20)|(14u<<16)|2u)
#define GD_DBT ((3u<<24)|(3u<<20)|(9u<<16)|1u)
#define GD_TDCO (22u<<8)
#define GD_FDCTL (BIT(4)|BIT(0))
