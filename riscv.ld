MEMORY
{
    IMEM (rx)  : ORIGIN = 0x00000000, LENGTH = 4K
    DMEM (rwx) : ORIGIN = 0x00002000, LENGTH = 4K
}

SECTIONS
{
    .text :
    {
        *(.text*)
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
    }
}

__stack_top = 0x00003000;
