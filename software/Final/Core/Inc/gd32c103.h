/* Register subset transcribed from GD32C10x User Manual Rev 2.0.
 * No vendor library, compiler runtime startup or CMSIS dependency. */
#pragma once
#include <stdint.h>
#include <stddef.h>
typedef volatile uint32_t Reg;
#define BIT(n) (1u<<(n))
#define MMIO(a) (*(Reg *)(uintptr_t)(a))
#define DEV(t,a) ((t *)(uintptr_t)(a))
extern uint32_t SystemCoreClock;
typedef struct {Reg CPUID,ICSR,VTOR,AIRCR,reserved[30],CPACR;} CoreSCB;
_Static_assert(offsetof(CoreSCB,CPACR)==0x88,"CPACR");
#define SCB DEV(CoreSCB,0xe000ed00)
#define SCB_ICSR_PENDSVSET_Msk BIT(28)
#define SCB_ICSR_PENDSVCLR_Msk BIT(27)
typedef struct {Reg CTRL,CYCCNT;} CycleCounter;
#define DWT DEV(CycleCounter,0xe0001000)
#define __NVIC_PRIO_BITS 4
#define __DMB() __asm volatile("dmb":::"memory")
#define __DSB() __asm volatile("dsb":::"memory")
#define __ISB() __asm volatile("isb":::"memory")
#define __NOP() __asm volatile("nop")
#define __disable_irq() __asm volatile("cpsid i":::"memory")
static inline uint32_t __get_PRIMASK(void){uint32_t r;__asm volatile("mrs %0,primask":"=r"(r));return r;}
static inline uint32_t __get_BASEPRI(void){uint32_t r;__asm volatile("mrs %0,basepri":"=r"(r));return r;}
static inline void __set_PRIMASK(uint32_t v){__asm volatile("msr primask,%0"::"r"(v):"memory");}
static inline void __set_BASEPRI(uint32_t v){__asm volatile("msr basepri,%0"::"r"(v):"memory");}
static inline void __set_BASEPRI_MAX(uint32_t v){__asm volatile("msr basepri_max,%0"::"r"(v):"memory");}
enum {SysTick_IRQn=-1,PendSV_IRQn=-2,DMA0_Channel6_IRQn=17,ADC0_1_IRQn=18,CAN0_RX0_IRQn=20,CAN0_RX1_IRQn=21,CAN0_EWMC_IRQn=22,I2C0_EV_IRQn=31,I2C0_ER_IRQn=32,USART0_IRQn=37};
static inline void NVIC_EnableIRQ(unsigned n){MMIO(0xe000e100u+4*(n/32))=BIT(n%32);}
static inline void NVIC_DisableIRQ(unsigned n){MMIO(0xe000e180u+4*(n/32))=BIT(n%32);__DSB();__ISB();}
static inline void NVIC_ClearPendingIRQ(unsigned n){MMIO(0xe000e280u+4*(n/32))=BIT(n%32);}
static inline void NVIC_SetPriority(int n,unsigned p){
    *(volatile uint8_t *)(uintptr_t)((n<0?0xe000ed24u:0xe000e400u)+n)=(uint8_t)(p<<4);
}
static inline void NVIC_SystemReset(void){__DSB();SCB->AIRCR=0x05fa0004;__DSB();for(;;){}}
static inline int SysTick_Config(unsigned n){
    if(!n || n>0x1000000u)return 1;
    MMIO(0xe000e014)=n-1;MMIO(0xe000e018)=0;MMIO(0xe000e010)=7;return 0;
}
typedef struct {Reg CTL,CFG0,INT,APB2RST,APB1RST,AHBEN,APB2EN,APB1EN,BDCTL,RSTSCK,AHBRST,CFG1;} GdRcu;
#define RCU DEV(GdRcu,0x40021000)
#define PMU_CTL MMIO(0x40007000)
typedef struct {Reg WS,KEY,OBKEY,STAT,CTL,ADDR;} GdFmc;
#define FMC DEV(GdFmc,0x40022000)
typedef struct {Reg CTL0,CTL1,ISTAT,OCTL,BOP,BC;} GdGpio;
#define GPIOA DEV(GdGpio,0x40010800)
#define GPIOB DEV(GdGpio,0x40010c00)
#define GPIOC DEV(GdGpio,0x40011000)
typedef struct {Reg CTL0,CTL1,SMCFG,DMAINTEN,INTF,SWEVG,CHCTL0,CHCTL1,CHCTL2,CNT,PSC,CAR,res,CH0CV,CH1CV,CH2CV,CH3CV;} GdTimer;
#define TIMER1 DEV(GdTimer,0x40000000)
#define TIMER2 DEV(GdTimer,0x40000400)
typedef struct {Reg STAT,CTL0,CTL1,SAMPT0,SAMPT1,res[4],WDHT,WDLT,RSQ0,RSQ1,RSQ2,r2[5],RDATA;} GdAdc;
#define ADC0 DEV(GdAdc,0x40012400)
#define ADC1 DEV(GdAdc,0x40012800)
_Static_assert(offsetof(GdAdc,RDATA)==0x4c && offsetof(GdTimer,CH3CV)==0x40,"sampling registers");
#define ADC_EOC BIT(1)
#define ADC_EOCIE BIT(5)
#define ADC_ENABLE BIT(0)
#define ADC_CAL BIT(2)
#define ADC_RSTCAL BIT(3)
#define ADC_TRIGGER BIT(20)
typedef struct {Reg CTL0,CTL1,SADDR0,SADDR1,DATA,STAT0,STAT1,CKCFG,RT;} GdI2c;
#define I2C0 DEV(GdI2c,0x40005400)
#define I2C_CTL0_I2CEN BIT(0)
#define I2C_CTL0_START BIT(8)
#define I2C_CTL0_STOP BIT(9)
#define I2C_CTL0_ACK BIT(10)
#define I2C_CTL0_SRESET BIT(15)
#define I2C_CTL1_ERRIE BIT(8)
#define I2C_CTL1_EVIE BIT(9)
#define I2C_CTL1_DMAON BIT(11)
#define I2C_CTL1_DMALST BIT(12)
#define I2C_STAT0_SBSEND BIT(0)
#define I2C_STAT0_ADDSEND BIT(1)
#define I2C_STAT0_BTC BIT(2)
#define I2C_STAT0_BERR BIT(8)
#define I2C_STAT0_LOSTARB BIT(9)
#define I2C_STAT0_AERR BIT(10)
#define I2C_STAT0_OUERR BIT(11)
#define I2C_STAT1_I2CBSY BIT(1)
#define I2C_CKCFG_FAST BIT(15)
typedef struct {Reg INTF,INTC;} GdDma;
typedef struct {Reg CTL,CNT,PADDR,MADDR;} GdDmaCh;
#define DMA0 DEV(GdDma,0x40020000)
#define DMA0_Channel6 DEV(GdDmaCh,0x40020080)
#define DMA_CHEN BIT(0)
#define DMA_FTFIE BIT(1)
#define DMA_ERRIE BIT(3)
#define DMA_MNAGA BIT(7)
#define DMA_HIGH BIT(13)
#define DMA_GIFC6 BIT(24)
#define DMA_FTFIF6 BIT(25)
#define DMA_ERRIF6 BIT(27)
typedef struct {Reg STAT,DATA,BAUD,CTL0;} GdUsart;
#define USART0 DEV(GdUsart,0x40013800)
#define USART_UEN BIT(13)
#define USART_REN BIT(2)
#define USART_TEN BIT(3)
#define USART_RBNEIE BIT(5)
#define USART_TBEIE BIT(7)
#define USART_FERR BIT(1)
#define USART_NERR BIT(2)
#define USART_ORERR BIT(3)
#define USART_RBNE BIT(5)
#define USART_TBE BIT(7)
typedef struct {Reg CTL,PSC,RLD,STAT;} GdFwdgt;
#define FWDGT DEV(GdFwdgt,0x40003000)
