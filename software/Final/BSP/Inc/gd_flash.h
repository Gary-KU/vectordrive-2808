#pragma once
#include <stdint.h>
#include <stdbool.h>
#define GD_CAL_BASE 0x0801e000u
#define GD_NODE_BASE 0x0801f000u
#define GD_PAGE 2048u
#ifndef GD_FLASH_PAGE_BYTES
#define GD_FLASH_PAGE_BYTES 1024u
#endif
_Static_assert(GD_FLASH_PAGE_BYTES==1024 || GD_FLASH_PAGE_BYTES==2048,"physical erase size");
_Static_assert(GD_CAL_BASE%GD_PAGE==0 && GD_NODE_BASE-GD_CAL_BASE==2*GD_PAGE &&
               GD_NODE_BASE+2*GD_PAGE==0x08020000u,"journal placement");
bool GdFlash_Open(void);
void GdFlash_Close(void);
bool GdFlash_Erase(uint32_t addr);
bool GdFlash_Push(uint32_t addr,uint16_t value);
