# tests/interrupt_test.S — proves the PLIC -> riscv_core.v interrupt-
# vectoring path (architecture doc Sec 6.7) works end-to-end over real
# JTAG/OpenOCD, not just in isolation.
#
# Written entirely in hand assembly, not C, because the ISR at the fixed
# 0x00000040 vector has no context-save/return mechanism: this core has no
# mstatus/mepc/mret (Sec 6.7), and riscv_core.v's pc_next mux forces PC
# back to isr_vector_addr_i on EVERY cycle irq_i stays asserted -- so the
# ISR and main() share the exact same register file with no compiler-
# managed save/restore in between. Only t3 needs to be pre-loaded by
# real_start before the interrupt is armed (see below for why) -- letting
# a C compiler pick registers here would risk it reusing t3 mid-print,
# silently breaking the claim.
#
# Flow:
#   1. Print "Hello Rajendra Sir!" with no trailing newline yet (the PLIC
#      is still disabled at this point -- enable_reg resets to 0 -- so
#      nothing can fire early).
#   2. Arm the PLIC: priority=1 (> threshold's power-on-reset value of 0),
#      enable=1 for source 1 (the UART).
#   3. Print the string's own trailing '\n' *after* arming. tx_busy
#      asserting for this specific write is what raises intr_src_1 ->
#      pending -> irq_o -> cpu.irq_i, diverting the core to the 0x40
#      vector. From the UART's point of view this byte is a completely
#      ordinary part of the greeting -- only the extra '!' that follows
#      it (step 4) proves the interrupt actually fired.
#   4. isr_vector (0x40): claim the interrupt with a plain `lw` whose
#      result is discarded -- the AXI read reaching plic.v's CLAIM
#      register is what actually clears claimed_reg/pending_reg; reg_write
#      is suppressed anyway while irq_i is still 1 (Sec 6.7), so there is
#      no way to use the loaded value even if we wanted to. Once the claim
#      takes effect, irq_i drops and the core is finally free to move past
#      this address -- until then, riscv_core.v's pc_next mux forces PC
#      straight back to 0x40 every single cycle, so nothing past this one
#      instruction can execute. t3 (PLIC_CLAIM) is the *only* register the
#      ISR needs pre-loaded, because it's the only one used before irq_i
#      has dropped.
#   5. 0x44 onward: irq_i has already dropped (the claim above took
#      effect), so this runs with completely normal fetch/reg_write --
#      free to compute addresses locally rather than relying on more
#      pre-loaded registers. Busy-waits on tx_busy first (the trigger
#      '\n' from step 3 may still be mid-transmission when the interrupt
#      fires -- writing TX_DATA before it's accepted would silently
#      clobber it, the same overrun hazard print_char guards against),
#      then prints '!' to prove the vectored jump actually happened, then
#      parks forever -- no mret path exists in this core, the same
#      terminal state as main's own infinite loop below.
#
# Expected UART byte stream: "Hello Rajendra Sir!\n!" -- the trailing '!'
# only appears if the PLIC->core wiring genuinely redirected execution to
# 0x40 and the claim genuinely cleared the interrupt; a broken/unwired
# path would either hang forever at 0x40 (nothing would ever claim it) or
# never print '!' at all.
.section .text
.global _start

.equ UART_TX_DATA,    0x10000000
.equ UART_STATUS,     0x10000008
.equ PLIC_PRIORITY0,  0x10001000
.equ PLIC_ENABLE,     0x10001008
.equ PLIC_CLAIM,      0x10001010
.equ CHAR_BANG,       0x21   # '!'
.equ CHAR_NEWLINE,    0x0a   # '\n'

_start:
    j    real_start           # 0x00: skip over the reserved vector region below

# ── Interrupt vector -- MUST start at exactly 0x00000040 ───────────────────
# (plic.v's IsrVectorAddr hardcodes this; see riscv_core.v's isr_vector_
# addr_i and the architecture doc's Sec 6.2/6.7.) Everything between
# _start's jump above and this .org is unreachable filler -- never fetched
# in normal operation, so the assembler's zero-padding there is harmless.
.org 0x40
isr_vector:
    lw   x0, 0(t3)             # claim (t3 = PLIC_CLAIM, loaded by real_start
                                # before the interrupt was ever armed); result
                                # discarded -- only the AXI read's side effect
                                # on plic.v's claimed_reg/pending_reg matters.

    # irq_i has now dropped (the claim above took effect), so everything
    # below runs with normal fetch/reg_write -- see file header step 5.
    li   t2, UART_STATUS
isr_wait_tx:
    lw   t6, 0(t2)
    andi t6, t6, 0x02
    bnez t6, isr_wait_tx       # wait for the trigger '\n' (may still be
                                # mid-transmission) to finish before
                                # overwriting TX_DATA -- see file header.
    li   t4, UART_TX_DATA
    li   t5, CHAR_BANG
    sw   t5, 0(t4)             # print '!' to prove the vectored jump occurred
isr_done:
    j    isr_done               # no mret/return path in this core -- park
                                 # here forever.

# ── Normal program flow, placed safely clear of the vector block above ────
.org 0x100
real_start:
    la   sp, __stack_top

    la   t0, __bss_start
    la   t1, __bss_end
    j    check_bss_loop
bss_loop:
    sw   x0, 0(t0)
    addi t0, t0, 4
check_bss_loop:
    blt  t0, t1, bss_loop

    # t3 must be loaded before PLIC_ENABLE is armed below -- see file
    # header: it's the only register the ISR needs pre-loaded, since it's
    # the only one used before irq_i has dropped.
    li   t3, PLIC_CLAIM

    # ---- print "Hello Rajendra Sir!" (no trailing '\n' yet -- PLIC is
    # still disabled, so none of this can fire the ISR early) ----
    la   a0, greeting
print_loop:
    lb   a1, 0(a0)
    beqz a1, wait_before_arm
    jal  ra, print_char
    addi a0, a0, 1
    j    print_loop

    # print_char returns as soon as its write handshake completes, *not*
    # once that character's own transmission finishes -- so tx_busy from
    # the greeting's last character ('!' in "Sir!") can still be high here.
    # Arming the PLIC while that's still in flight would let the ISR fire
    # off the tail end of that transmission instead of the '\n' trigger
    # below, so the '\n' would never actually get written at all (this was
    # observed directly: the ISR ran and printed '!' correctly, but the
    # '\n' never appeared in the UART output). Wait for it to fully settle
    # first.
    li   t2, UART_STATUS
wait_before_arm:
    lw   t6, 0(t2)
    andi t6, t6, 0x02
    bnez t6, wait_before_arm

arm_plic:
    # priority=1 (> threshold's power-on-reset value of 0), enable=1 for
    # PLIC source 1 (the UART) -- see plic.v's register map.
    li   t0, PLIC_PRIORITY0
    li   t1, 1
    sw   t1, 0(t0)
    li   t0, PLIC_ENABLE
    sw   t1, 0(t0)

    # ---- trigger: send the greeting's own trailing '\n' now that the
    # PLIC is armed -- see file header step 3. ----
    li   a1, CHAR_NEWLINE
    jal  ra, print_char

main_done:
    j    main_done             # infinite loop, per the test's requirement
                                # (also the natural fallback if the
                                # interrupt were ever slower to fire than
                                # expected -- main never falls through
                                # past this point either way).

# print_char(a1): busy-wait on UART_STATUS's real tx_busy bit, then write
# a1 to UART_TX_DATA.
#
# tests/UART.C's print_char checks STATUS & 0x08 and calls it "tx_busy",
# but per uart_axil.v's actual read-side concatenation
# (`{rx_frame_error, rx_overrun_error, rx_busy, tx_busy, rx_valid_reg}`,
# MSB first), bit 0x08 is rx_overrun_error and tx_busy is really bit
# 0x02. UART.C's busy-wait is therefore a no-op (rx_overrun_error never
# asserts in these tests) -- it happens to work anyway because a
# C-compiled print loop has enough incidental per-character overhead to
# stay clear of the UART's real accept latency even at the fast
# prescale=4 test rate. This hand-written assembly loop is tighter and
# does not have that same accidental margin: with the same 0x08 mask,
# transmitted characters were observed being silently overwritten before
# the UART accepted them (confirmed by running this test and seeing
# roughly half the greeting's characters missing from the captured UART
# output). Masking the real tx_busy bit (0x02) here fixes it. Not changed
# in tests/UART.C itself -- that regression already passes and isn't part
# of this test's scope; see architecture doc Sec 6.7's addendum.
print_char:
    li   t2, UART_STATUS
pc_wait:
    lw   t6, 0(t2)
    andi t6, t6, 0x02
    bnez t6, pc_wait
    li   t4, UART_TX_DATA
    sw   a1, 0(t4)
    ret

.section .rodata
greeting:
    .asciz "Hello Rajendra Sir!"
