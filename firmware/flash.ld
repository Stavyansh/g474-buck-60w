/* STM32G474RBT3 (128 KB) or RET6 (512 KB). The program stays inside the first 60 KB; the 4 KB after it
 * hold the calibration. */
ENTRY(Reset_Handler)
_estack = ORIGIN(RAM) + LENGTH(RAM);
MEMORY
{
  FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 60K
  RAM   (xrw) : ORIGIN = 0x20000000, LENGTH = 96K
}
SECTIONS
{
  .isr_vector : { KEEP(*(.isr_vector)) . = ALIGN(8); } >FLASH
  .text : { *(.text .text.*) *(.glue_7*) KEEP(*(.init)) KEEP(*(.fini)) . = ALIGN(8); _etext = .; } >FLASH
  .rodata : { *(.rodata .rodata.*) . = ALIGN(8); } >FLASH
  .ARM.exidx : { __exidx_start = .; *(.ARM.exidx*) __exidx_end = .; } >FLASH
  .init_array : {
    PROVIDE_HIDDEN(__preinit_array_start = .); KEEP(*(.preinit_array*)) PROVIDE_HIDDEN(__preinit_array_end = .);
    PROVIDE_HIDDEN(__init_array_start = .); KEEP(*(SORT(.init_array.*))) KEEP(*(.init_array*)) PROVIDE_HIDDEN(__init_array_end = .);
    PROVIDE_HIDDEN(__fini_array_start = .); KEEP(*(SORT(.fini_array.*))) KEEP(*(.fini_array*)) PROVIDE_HIDDEN(__fini_array_end = .);
    . = ALIGN(8);
  } >FLASH
  _sidata = LOADADDR(.data);
  .data : { . = ALIGN(8); _sdata = .; *(.data .data.*) *(.RamFunc .RamFunc.*) . = ALIGN(8); _edata = .; } >RAM AT>FLASH
  .bss (NOLOAD) : { . = ALIGN(8); _sbss = .; __bss_start__ = .; *(.bss .bss.*) *(COMMON) . = ALIGN(8); _ebss = .; __bss_end__ = .; } >RAM
  .noinit (NOLOAD) : { *(.noinit) . = ALIGN(8); } >RAM
  ._stack (NOLOAD) : { PROVIDE(end = .); PROVIDE(_end = .); . = . + 0x1000; } >RAM   /* fails to link if RAM runs out */
}
