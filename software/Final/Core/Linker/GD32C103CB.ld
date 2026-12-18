ENTRY(Reset_Handler)
MEMORY {
 FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 120K
 RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 28K
 STACK (rw) : ORIGIN = 0x20007000, LENGTH = 4K
}
_estack = ORIGIN(STACK) + LENGTH(STACK);
SECTIONS {
 .vectors : { KEEP(*(.vectors)) } > FLASH
 .text : { *(.text*) *(.rodata*) . = ALIGN(4); } > FLASH
 .ARM.extab : { *(.ARM.extab*) } > FLASH
 .ARM.exidx : { __exidx_start = .; *(.ARM.exidx*) __exidx_end = .; } > FLASH
 .data : { . = ALIGN(4); _sdata = .; *(.data*) . = ALIGN(4); _edata = .; } > RAM AT> FLASH
 _sidata = LOADADDR(.data);
 .bss (NOLOAD) : { . = ALIGN(8); _sbss = .; *(.bss*) *(COMMON) . = ALIGN(8); _ebss = .; } > RAM
 .stack (NOLOAD) : { . += LENGTH(STACK); } > STACK
 /DISCARD/ : { *(.comment*) *(.note*) }
}
ASSERT(LOADADDR(.data)+SIZEOF(.data)<=0x0801E000,"journal overlap")
