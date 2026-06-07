.section .text
.global _start

_start:
    # Set up stack pointer
    la sp, __stack_top

    # Zero out .bss section
    la t0, __bss_start
    la t1, __bss_end
    jal x0, _check_bss_loop

_bss_loop:
    sw x0, 0(t0)
    addi t0, t0, 4

_check_bss_loop:
    blt t0, t1, _bss_loop

    # Call main
    jal x1, main

    # Store return value (x10) to output register at 0x00008000
    li t0, 0x00008000
    sw x10, 0(t0)

    # Infinite NOP loop
_loop:
    addi x0, x0, 0
    jal x0, _loop
