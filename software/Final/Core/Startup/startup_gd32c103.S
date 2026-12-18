.syntax unified
.cpu cortex-m4
.fpu fpv4-sp-d16
.thumb
.section .vectors,"a",%progbits
 .word _estack /* -16 */
 .word Reset_Handler /* -15 */
 .word NMI_Handler /* -14 */
 .word HardFault_Handler /* -13 */
 .word MemManage_Handler /* -12 */
 .word BusFault_Handler /* -11 */
 .word UsageFault_Handler /* -10 */
 .word 0 /* -9 */
 .word 0 /* -8 */
 .word 0 /* -7 */
 .word 0 /* -6 */
 .word HardFault_Handler /* -5 */
 .word HardFault_Handler /* -4 */
 .word 0 /* -3 */
 .word PendSV_Handler /* -2 */
 .word SysTick_Handler /* -1 */
 .word HardFault_Handler /* 0 */
 .word HardFault_Handler /* 1 */
 .word HardFault_Handler /* 2 */
 .word HardFault_Handler /* 3 */
 .word HardFault_Handler /* 4 */
 .word HardFault_Handler /* 5 */
 .word HardFault_Handler /* 6 */
 .word HardFault_Handler /* 7 */
 .word HardFault_Handler /* 8 */
 .word HardFault_Handler /* 9 */
 .word HardFault_Handler /* 10 */
 .word HardFault_Handler /* 11 */
 .word HardFault_Handler /* 12 */
 .word HardFault_Handler /* 13 */
 .word HardFault_Handler /* 14 */
 .word HardFault_Handler /* 15 */
 .word HardFault_Handler /* 16 */
 .word DMA0_Channel6_IRQHandler /* 17 */
 .word ADC0_1_IRQHandler /* 18 */
 .word HardFault_Handler /* 19 */
 .word CAN0_RX0_IRQHandler /* 20 */
 .word CAN0_RX1_IRQHandler /* 21 */
 .word CAN0_EWMC_IRQHandler /* 22 */
 .word HardFault_Handler /* 23 */
 .word HardFault_Handler /* 24 */
 .word HardFault_Handler /* 25 */
 .word HardFault_Handler /* 26 */
 .word HardFault_Handler /* 27 */
 .word HardFault_Handler /* 28 */
 .word HardFault_Handler /* 29 */
 .word HardFault_Handler /* 30 */
 .word I2C0_EV_IRQHandler /* 31 */
 .word I2C0_ER_IRQHandler /* 32 */
 .word HardFault_Handler /* 33 */
 .word HardFault_Handler /* 34 */
 .word HardFault_Handler /* 35 */
 .word HardFault_Handler /* 36 */
 .word USART0_IRQHandler /* 37 */
 .word HardFault_Handler /* 38 */
 .word HardFault_Handler /* 39 */
 .word HardFault_Handler /* 40 */
 .word HardFault_Handler /* 41 */
 .word HardFault_Handler /* 42 */
 .word HardFault_Handler /* 43 */
 .word HardFault_Handler /* 44 */
 .word HardFault_Handler /* 45 */
 .word HardFault_Handler /* 46 */
 .word HardFault_Handler /* 47 */
 .word HardFault_Handler /* 48 */
 .word HardFault_Handler /* 49 */
 .word HardFault_Handler /* 50 */
 .word HardFault_Handler /* 51 */
 .word HardFault_Handler /* 52 */
 .word HardFault_Handler /* 53 */
 .word HardFault_Handler /* 54 */
 .word HardFault_Handler /* 55 */
 .word HardFault_Handler /* 56 */
 .word HardFault_Handler /* 57 */
 .word HardFault_Handler /* 58 */
 .word HardFault_Handler /* 59 */
 .word HardFault_Handler /* 60 */
 .word HardFault_Handler /* 61 */
 .word HardFault_Handler /* 62 */
 .word HardFault_Handler /* 63 */
 .word HardFault_Handler /* 64 */
 .word HardFault_Handler /* 65 */
 .word HardFault_Handler /* 66 */
 .word HardFault_Handler /* 67 */
 .word HardFault_Handler /* 68 */
 .word HardFault_Handler /* 69 */
 .word HardFault_Handler /* 70 */
 .word HardFault_Handler /* 71 */
 .word HardFault_Handler /* 72 */
 .word HardFault_Handler /* 73 */
 .word HardFault_Handler /* 74 */
 .word HardFault_Handler /* 75 */
 .word HardFault_Handler /* 76 */
 .word HardFault_Handler /* 77 */
 .word HardFault_Handler /* 78 */
 .word HardFault_Handler /* 79 */
 .word HardFault_Handler /* 80 */
 .word HardFault_Handler /* 81 */
 .word HardFault_Handler /* 82 */
 .word HardFault_Handler /* 83 */
 .word HardFault_Handler /* 84 */
 .word HardFault_Handler /* 85 */
 .word HardFault_Handler /* 86 */
 .word HardFault_Handler /* 87 */
 .word HardFault_Handler /* 88 */
 .word HardFault_Handler /* 89 */
 .word HardFault_Handler /* 90 */
 .word HardFault_Handler /* 91 */
 .word HardFault_Handler /* 92 */
 .word HardFault_Handler /* 93 */
 .word HardFault_Handler /* 94 */
 .word HardFault_Handler /* 95 */

.section .text.Reset_Handler,"ax",%progbits
.global Reset_Handler
.thumb_func
Reset_Handler:
 bl SystemInit
 ldr r0, =_sidata
 ldr r1, =_sdata
 ldr r2, =_edata
1: cmp r1, r2
 bhs 2f
 ldr r3, [r0], #4
 str r3, [r1], #4
 b 1b
2: ldr r1, =_sbss
 ldr r2, =_ebss
 movs r3, #0
3: cmp r1, r2
 bhs 4f
 str r3, [r1], #4
 b 3b
4: bl main
 b HardFault_Handler
