#include "gd32c103.h"
uint32_t SystemCoreClock = 8000000u;
void SystemInit(void)
{
    SCB->CPACR |= 15u << 20;
    __DSB();
    __ISB();
    SCB->VTOR=0x08000000u;
    /* The clock tree is brought up only after forcing common EN low. */
}
