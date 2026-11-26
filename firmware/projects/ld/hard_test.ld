/* Standalone CH572D hard_test image: full 240 KB code area, no DFU/boot chain. */
ENTRY(_start)

MEMORY
{
    FLASH (rx)  : ORIGIN = 0x00000000, LENGTH = 240K
    RAM   (xrw) : ORIGIN = 0x20000000, LENGTH = 12K
}

STACK_SIZE = 1024;

SECTIONS
{
    .init : { KEEP(*(SORT_NONE(.init))) } > FLASH

    .highcode ORIGIN(RAM) : AT(LOADADDR(.init) + SIZEOF(.init))
    {
        _highcode_vma_start = .;
        KEEP(*(.vector))
        *(.highcode)
        *(.highcode.*)
        . = ALIGN(4);
        _highcode_vma_end = .;
    } > RAM
    _highcode_lma = LOADADDR(.highcode);

    .text (LOADADDR(.highcode) + SIZEOF(.highcode)) : ALIGN(4)
    {
        KEEP(*(SORT_NONE(.handle_reset)))
        KEEP(*(SORT_NONE(.vector_handler)))
        *(.text .text.*)
        *(.rodata .rodata.*)
        *(.srodata .srodata.*)
        . = ALIGN(4);
    } > FLASH

    .data : ALIGN(4)
    {
        _data_vma = .;
        __global_pointer$ = . + 0x800;
        *(.data .data.*)
        *(.sdata .sdata.*)
        . = ALIGN(4);
        _edata = .;
    } > RAM AT> FLASH
    _data_lma = LOADADDR(.data);

    /* Keep a flash load image for bss so the binary conversion stays within
     * the code area; startup still clears it before main runs. */
    .bss : ALIGN(4)
    {
        _sbss = .;
        *(.bss .bss.*)
        *(.sbss .sbss.*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
    } > RAM AT> FLASH

    .stack ORIGIN(RAM) + LENGTH(RAM) :
    {
        _eusrstack = .;
    } > RAM

    /DISCARD/ : { *(.comment .note .eh_frame .eh_frame.*) }

    ASSERT(SIZEOF(.init) == 4, "WCH option word requires a 4-byte startup jump")
    ASSERT((_vector_base & 1023) == 0, "RAM interrupt vector must be 1024-byte aligned")
    ASSERT(_ebss <= ORIGIN(RAM) + LENGTH(RAM) - STACK_SIZE, "RAM data overlaps the reserved stack")
    ASSERT(_eusrstack == ORIGIN(RAM) + LENGTH(RAM), "stack top is not at the end of RAM")
}
