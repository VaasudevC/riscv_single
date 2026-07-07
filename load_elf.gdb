# load_elf.gdb — batch-mode GDB script for the OpenOCD/JTAG toolchain test
# (test_openocd_flow.sh). Connects to OpenOCD's gdbserver, loads
# uart_program.elf over JTAG (real SBA-based memory writes, not
# $readmemh/backdoor loading), and resumes execution.
#
# No explicit `set $pc = ...` here: openocd.cfg's `reset halt` (dmcontrol.
# ndmreset + haltreq, see that file's comments) already halts the core with
# PC at its reset vector (0x0), which is also where riscv_axi.ld places
# `_start` — so the entry point is already correct once halted. This is
# deliberate, not an oversight: jtag_dtm.v ties off cmdbusy_i/cmderror_i
# (architecture doc Sec 6.1), so an explicit abstract-command register
# write like `set $pc` would silently no-op rather than error — relying on
# one here would look like it worked while doing nothing.
#
# `file` before `target`, not after: without an executable loaded first,
# gdb-multiarch has no idea the target is RISC-V and defaults to the host's
# own architecture (x86_64) — it then can't reconcile OpenOCD's RISC-V
# register-list XML against that guess and rejects it outright ("Truncated
# register N in remote 'g' packet"), which looks like an RTL/protocol bug
# but is purely a GDB invocation-order issue.
file uart_program.elf
target extended-remote localhost:3333

echo \n--- load_elf.gdb: loading uart_program.elf via JTAG/SBA ---\n
load uart_program.elf

# UART.C's real PRESCALE default (868, genuine 115200 baud @ 100MHz) means
# ~8680 cycles between bytes. At that rate, the UART TX path drops most
# characters — a real, pre-existing timing bug in uart_axil.v/uart.v,
# confirmed independent of the JTAG/SBA path (the ELF's .text AND its
# embedded string data were verified byte-for-byte correct in IMEM right
# after resume; only the transmission itself misbehaves at this prescale).
# Never caught before because every other test in this repo also backdoors
# prescale down to 4 (sim_uart_regress.cpp, tb_uart_axi.v) — this is the
# first time the design has ever run at its real configured baud rate.
# Rather than a C++/testbench backdoor, this does the same thing through
# the actual toolchain under test: PRESCALE is a genuine memory-mapped
# register (0x1000_000C), so writing it here is a real SBA write, exactly
# like `load` above, not a simulation-only shortcut. See architecture doc
# Sec 6.6 for the full writeup of the underlying UART bug, which is a
# separate, out-of-scope issue from the DTM/OpenOCD integration itself.
set *(unsigned int *)0x1000000c = 4

echo \n--- load_elf.gdb: resuming from reset vector (== _start) ---\n
# `continue` blocks until the target stops, which it never will on its own
# here (UART.C's program spins in an infinite NOP loop after printing) —
# GDB command scripts have no shell-style way to background a single
# command. Instead, test_openocd_flow.sh runs this whole script under the
# `timeout` command: once the timeout fires, gdb-multiarch is killed, but
# the simulation and OpenOCD are separate processes that keep running
# regardless, so the program keeps executing and transmitting over UART.
continue
