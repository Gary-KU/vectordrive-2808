#include "gd_flash.h"
#include "gd32c103.h"
#include "board.h"
#define ERRORS (BIT(2)|BIT(3)|BIT(4))
#define FLAGS (ERRORS|BIT(5))
static uint32_t next,words[2];
static bool ready(void)
{
    uint32_t start=Board_CycleCount();
    while (FMC->STAT & BIT(0))
        if (Board_CycleCount()-start>=BOARD_CORE_HZ/20u) return false;
    return !(FMC->STAT & ERRORS);
}
bool GdFlash_Open(void)
{
    if (Board_DriverEnabled()) return false;
    if (FMC->CTL & BIT(7)) {
        FMC->KEY=0x45670123u;
        FMC->KEY=0xcdef89abu;
    }
    FMC->STAT=FLAGS;
    next=0;
    return !(FMC->CTL & BIT(7)) && (FMC->WS & BIT(15)) && ready();
}
void GdFlash_Close(void) {FMC->CTL=BIT(7); next=0;}
bool GdFlash_Erase(uint32_t addr)
{
    if (addr<GD_CAL_BASE || addr>0x08020000u-GD_PAGE || addr%GD_PAGE) return false;
    for (unsigned off=0;off<GD_PAGE;off+=GD_FLASH_PAGE_BYTES) {
        if (!ready()) return false;
        FWDGT->CTL=0xaaaau;
        FMC->STAT=FLAGS;
        FMC->CTL=BIT(1);
        FMC->ADDR=addr+off;
        FMC->CTL|=BIT(6);
        bool ok=ready();
        FMC->CTL=0;
        if (!ok) return false;
    }
    return true;
}
/* Sole writer, with IRQs off and EN low until reset. Stage halfwords
 * in order. Commit marker and CRC occupy the final doubleword. */
bool GdFlash_Push(uint32_t addr,uint16_t value)
{
    if (addr<GD_CAL_BASE || addr>=0x08020000u || (addr&1u)) return false;
    const unsigned pos=(addr>>1)&3u;
    if (pos==0) {
        if (MMIO(addr)!=UINT32_MAX || MMIO(addr+4)!=UINT32_MAX) return false;
        next=addr;
        words[0]=words[1]=0;
    }
    if (addr!=next) return false;
    words[pos/2]|=(uint32_t)value<<((pos&1u)*16);
    next+=2;
    if (pos<3) return true;
    addr-=6;
    if (!ready()) return false;
    FMC->STAT=FLAGS;
    FMC->CTL=BIT(0);
    MMIO(addr)=words[0];
    MMIO(addr+4)=words[1];
    __DSB();
    bool ok=ready();
    FMC->CTL=0;
    return ok && MMIO(addr)==words[0] && MMIO(addr+4)==words[1];
}
