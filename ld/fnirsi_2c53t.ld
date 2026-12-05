/* Stock IAP vectors start after the factory calibration page at 0x08006000.
   Reserve the upper 64 KiB, as in the reference application's layout. */
ENTRY(Reset_Handler)
MEMORY {
    FLASH (rx) : ORIGIN = 0x08007000, LENGTH = 932K
    RAM (rwx)  : ORIGIN = 0x20000000, LENGTH = 224K - 32
}
_estack = ORIGIN(RAM) + LENGTH(RAM);
_stack_probe_bottom = _estack - 8192;
SECTIONS {
    .isr_vector : { KEEP(*(.isr_vector)) } > FLASH
    .text : {
        *(.text .text.* .rodata .rodata.*)
        KEEP(*(.init .fini))
        . = ALIGN(4);
    } > FLASH
    .ARM.extab : { *(.ARM.extab*) } > FLASH
    .ARM.exidx : {
        __exidx_start = .;
        *(.ARM.exidx*)
        __exidx_end = .;
    } > FLASH
    .preinit_array : {
        PROVIDE_HIDDEN(__preinit_array_start = .);
        KEEP(*(.preinit_array*))
        PROVIDE_HIDDEN(__preinit_array_end = .);
    } > FLASH
    .init_array : {
        PROVIDE_HIDDEN(__init_array_start = .);
        KEEP(*(SORT(.init_array.*)))
        KEEP(*(.init_array))
        PROVIDE_HIDDEN(__init_array_end = .);
    } > FLASH
    .fini_array : {
        PROVIDE_HIDDEN(__fini_array_start = .);
        KEEP(*(SORT(.fini_array.*)))
        KEEP(*(.fini_array))
        PROVIDE_HIDDEN(__fini_array_end = .);
    } > FLASH
    .data : {
        . = ALIGN(4);
        _sdata = .;
        *(.data .data.*)
        . = ALIGN(4);
        _edata = .;
    } > RAM AT > FLASH
    _sidata = LOADADDR(.data);
    .bss (NOLOAD) : {
        . = ALIGN(8);
        _sbss = .;
        *(.bss .bss.* COMMON)
        *(.scpi_measure)
        . = ALIGN(8);
        _ebss = .;
    } > RAM
    _end = .;
    end = .;
    ASSERT(ADDR(.isr_vector) == 0x08007000, "Invalid factory IAP vector address")
    ASSERT(LOADADDR(.data) + SIZEOF(.data) <= 0x080F0000, "Factory IAP image exceeds reserved flash boundary")
    ASSERT(_end <= _stack_probe_bottom, "FNIRSI needs at least 8 KiB for stack")
}
