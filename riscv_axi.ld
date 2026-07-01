MEMORY
{
    IMEM (rx)  : ORIGIN = 0x00000000, LENGTH = 64K
    DMEM (rwx) : ORIGIN = 0x00010000, LENGTH = 64K
}

SECTIONS
{
    .text :
    {
        *(.text*)
        *(.rodata*)
    } > IMEM

    .data :
    {
        *(.data*)
    } > DMEM

    .bss :
    {
        __bss_start = .;
        *(.bss*)
        __bss_end = .;
    } > DMEM

    /DISCARD/ :
    {
        *(.note.GNU-stack)
        *(.gnu_attributes)
        *(.eh_frame*)
        *(.comment)
        *(.riscv.attributes)
    }
}

__stack_top = 0x00020000;
