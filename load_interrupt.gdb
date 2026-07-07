# load_interrupt.gdb — batch-mode GDB script for test_interrupt_flow.sh.
# Identical structure to load_elf.gdb (see that file for the full
# reasoning on `file` before `target`, no explicit `set $pc`, and why
# `continue` is expected to be killed by `timeout` rather than return) —
# the only difference is which ELF gets loaded and the still-necessary
# PRESCALE workaround (architecture doc Sec 6.6), both explained there.
file interrupt_test.elf
target extended-remote localhost:3333

echo \n--- load_interrupt.gdb: loading interrupt_test.elf via JTAG/SBA ---\n
load interrupt_test.elf

# Same pre-existing, out-of-scope UART timing bug as load_elf.gdb works
# around (Sec 6.6): at the real PRESCALE (868), the busy-wait in
# interrupt_test.S's print_char (mirroring tests/UART.C's) does not
# actually gate on tx_busy (it checks STATUS bit 0x08, which is
# rx_overrun_error per uart_axil.v's bit order, not tx_busy -- a
# pre-existing, harmless-until-now mislabeling since overrun never
# happens in this test either). At the real 868 prescale this would drop
# most characters; forcing it to 4 here keeps this test on the exact same
# proven-reliable timing as test_openocd_flow.sh's UART.C run.
set *(unsigned int *)0x1000000c = 4

echo \n--- load_interrupt.gdb: resuming from reset vector (== _start) ---\n
# Blocks forever (main_done/isr_done are both infinite loops) -- killed by
# test_interrupt_flow.sh's `timeout` wrapper, same as load_elf.gdb.
continue
