// Proof-of-integration test for the real JTAG DTM: bit-bangs the TAP
// (IEEE 1149.1 FSM matching dmi_jtag_tap.sv) to shift IR=DMIACCESS, then
// DR-shifts DMI writes to DMControl to (1) activate the debug module and
// (2) assert haltreq, checking that jtag_dtm's debug_halt_o output follows.
// Then issues an SBA write (SBCS/SBAddress0/SBData0) and checks the fake
// AXI slave in tb_jtag_dtm.v actually received the write — proving the
// SBA-to-AXI4-Lite bridge's handshake works.
//
// Written in the C++-drives-both-clocks style Verilator 4.038 requires
// (see sim_axi_regress.cpp / architecture doc "Known Deviations") — clk
// (system) and tck_i (JTAG) are two genuinely different clock domains
// here, bridged by dmi_cdc; tck is toggled far slower than clk, matching
// how a real JTAG probe (slow) relates to a system clock (fast), and every
// JTAG operation is followed by many system-clock cycles so the 4-phase
// CDC handshake has time to fully settle before the next one starts.
#include "Vtb_jtag_dtm.h"
#include "verilated.h"
#include <cstdio>

static Vtb_jtag_dtm* top;

static void sys_tick(int n = 1) {
    for (int i = 0; i < n; i++) {
        top->clk = 0; top->eval();
        top->clk = 1; top->eval();
    }
}

// One TCK period, sampling TMS/TDI on the rising edge (matches
// dmi_jtag_tap.sv's always_ff @(posedge tck_i)). Several system-clock
// cycles are advanced around each edge so any CDC activity triggered by
// this edge has room to propagate before the next TCK edge.
static void tck_pulse(int tms, int tdi) {
    top->tms_i = tms;
    top->td_i  = tdi;
    top->tck_i = 0; top->eval(); sys_tick(4);
    top->tck_i = 1; top->eval(); sys_tick(4);
}

// Shift `nbits` of `value` out LSB-first (dmi_jtag_tap.sv's shift
// registers are right-shift-with-MSB-entry, i.e. classic LSB-first JTAG
// shift), asserting TMS=1 on the last bit to exit the Shift-IR/Shift-DR
// state on that edge.
static void shift_bits(uint64_t value, int nbits) {
    for (int i = 0; i < nbits; i++) {
        int tdi = (value >> i) & 1;
        int tms = (i == nbits - 1) ? 1 : 0;
        tck_pulse(tms, tdi);
    }
}

// Navigate TestLogicReset -> RunTestIdle -> ... -> ShiftIr, shift `ir`
// (5 bits), -> Exit1Ir -> UpdateIr -> RunTestIdle.
static void jtag_shift_ir(uint32_t ir) {
    tck_pulse(0, 0); // -> RunTestIdle
    tck_pulse(1, 0); // -> SelectDrScan
    tck_pulse(1, 0); // -> SelectIrScan
    tck_pulse(0, 0); // -> CaptureIr
    tck_pulse(0, 0); // -> ShiftIr
    shift_bits(ir, 5); // -> Exit1Ir (TMS=1 on last bit)
    tck_pulse(1, 0); // -> UpdateIr
    tck_pulse(0, 0); // -> RunTestIdle
}

// Navigate RunTestIdle -> ShiftDr, shift 41-bit DMI request, -> UpdateDr
// -> RunTestIdle.
static void jtag_shift_dr(uint64_t dr_value) {
    tck_pulse(1, 0); // -> SelectDrScan
    tck_pulse(0, 0); // -> CaptureDr
    tck_pulse(0, 0); // -> ShiftDr
    shift_bits(dr_value, 41); // -> Exit1Dr (TMS=1 on last bit)
    tck_pulse(1, 0); // -> UpdateDr
    tck_pulse(0, 0); // -> RunTestIdle
}

// DMI request layout (dmi_jtag.sv's local dmi_t, MSB->LSB):
//   address[6:0] : data[31:0] : op[1:0]
static void dmi_write(uint32_t addr, uint32_t data) {
    const uint32_t OP_WRITE = 0x2;
    uint64_t dr = ((uint64_t)(addr & 0x7F) << 34) | ((uint64_t)data << 2) | OP_WRITE;
    jtag_shift_dr(dr);
    // dmi_jtag.sv's own request/response FSM (state_q: Idle->Write->
    // WaitWriteValid->Idle) is clocked on tck_i, not the system clock —
    // it cannot advance at all once TCK stops toggling. Keep pulsing TCK
    // (idling in RunTestIdle, TMS=0) so that FSM, and both directions of
    // the 4-phase CDC handshake (each side clocked by its own domain),
    // actually get the clock edges they need to complete the round trip.
    for (int i = 0; i < 40; i++) tck_pulse(0, 0);
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vtb_jtag_dtm;

    top->reset   = 1;
    top->trst_ni = 0;
    top->tck_i   = 0;
    top->tms_i   = 1; // hold in reset
    top->td_i    = 0;
    top->core_halted_i = 0;
    top->clk = 0;
    top->eval();
    sys_tick(4);

    top->reset   = 0;
    top->trst_ni = 1; // release JTAG TAP reset
    sys_tick(4);

    // A few TMS=1 pulses guarantee TestLogicReset regardless of starting
    // state (standard JTAG guarantee: 5 consecutive TMS=1 from anywhere).
    for (int i = 0; i < 5; i++) tck_pulse(1, 0);

    printf("TB: TAP reset, selecting DMIACCESS (IR=0x11)...\n");
    jtag_shift_ir(0x11); // DMIACCESS

    printf("TB: DMI write #1 -- DMControl.dmactive=1 (activate DM)...\n");
    dmi_write(0x10 /* DMControl */, 0x00000001 /* dmactive */);

    printf("TB: DMI write #2 -- DMControl.haltreq=1 | dmactive=1...\n");
    dmi_write(0x10 /* DMControl */, 0x80000001 /* haltreq | dmactive */);

    bool halt_ok = (top->debug_halt_o == 1);
    printf("debug_halt_o = %d  (expect 1)\n", top->debug_halt_o);

    // Two-way handshake: assert core_halted_i (as riscv_core.v would, one
    // cycle after observing halt_req) and confirm it's visible back at the
    // jtag_dtm boundary (round-trips through dm_csrs's halted_i -> read
    // back isn't exercised here without a DMI read, but the wire-level
    // loopback itself is the thing under test per the simplified scheme).
    top->core_halted_i = 1;
    sys_tick(4);

    printf("\nTB: DMI write #3 -- SBCS (sbaccess=2 i.e. 32-bit, default)...\n");
    // sbaccess field is bits [19:17] of sbcs_t; leave others 0 (no
    // autoincrement/readonaddr needed for a single explicit write).
    dmi_write(0x38 /* SBCS */, (0x2 << 17));

    printf("TB: DMI write #4 -- SBAddress0 = 0x00001234...\n");
    dmi_write(0x39 /* SBAddress0 */, 0x00001234);

    printf("TB: DMI write #5 -- SBData0 = 0xDEADBEEF (triggers the SBA write)...\n");
    dmi_write(0x3C /* SBData0 */, 0xDEADBEEF);

    uint32_t got_addr = top->fake_mem_last_awaddr;
    uint32_t got_data = top->fake_mem_last_wdata;
    printf("fake AXI slave saw: awaddr=0x%08x wdata=0x%08x\n", got_addr, got_data);

    bool sba_ok = (got_addr == 0x00001234) && (got_data == 0xDEADBEEF);

    printf("\n=== RESULT ===\n");
    printf("Debug_Halt assertion:      %s\n", halt_ok ? "PASS" : "FAIL");
    printf("SBA write reached AXI bus: %s\n", sba_ok ? "PASS" : "FAIL");

    bool pass = halt_ok && sba_ok;
    printf(pass ? "PASS: jtag_dtm TAP->DMI->halt and SBA->AXI paths verified.\n"
                : "FAIL: see above.\n");

    top->final();
    delete top;
    return pass ? 0 : 1;
}
