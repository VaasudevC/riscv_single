// Verilator-native replica of tb_riscv_axi_system.v's IF/MEM regression
// (same test program, same pass/fail check) — written because Verilator
// 4.038 can't run the original @(posedge clk)-based Verilog testbench (see
// architecture doc's "Known Deviations" section), and riscv_axi_system.v
// now unconditionally requires Verilator (dm:: package types). Clock is
// driven from C++, not from Verilog timing controls, matching Verilator's
// own idiom for this version.
#include "Vriscv_axi_system.h"
#include "Vriscv_axi_system__Syms.h"
#include "verilated.h"

static void tick(Vriscv_axi_system* top) {
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Vriscv_axi_system* top = new Vriscv_axi_system;

    top->reset   = 1;
    top->dm_reset = 1;   // DTM not exercised here; tie to the same reset
    top->uart_rxd = 1;   // UART idle
    top->tck_i   = 0;    // JTAG idle — DTM inactive for this test
    top->tms_i   = 0;
    top->trst_ni = 0;    // TAP held in reset (inactive)
    top->td_i    = 0;
    top->clk     = 0;
    top->eval();

    // Let sub-module initial blocks settle, same as the original testbench.
    tick(top);
    tick(top);

    // Same test program as tb_riscv_axi_system.v:
    //   addi x1, x0, 0x42 ; lui x3, 0x10 ; sw x1,0(x3) ; lw x2,0(x3) ; jal x0,0
    //
    // Verilator 4.038 doesn't expose a `rootp`-style pointer tree on the
    // outer class (that's a newer-Verilator convenience) — hierarchy
    // access for this version goes through the symbol table instead:
    // top->__VlSymsp->TOP__<full_dotted_path>, as embedded objects (dot,
    // not arrow).
    auto& syms = *top->__VlSymsp;
    syms.TOP__riscv_axi_system__imem.mem[0] = 0x04200093;
    syms.TOP__riscv_axi_system__imem.mem[1] = 0x000101B7;
    syms.TOP__riscv_axi_system__imem.mem[2] = 0x0011A023;
    syms.TOP__riscv_axi_system__imem.mem[3] = 0x0001A103;
    syms.TOP__riscv_axi_system__imem.mem[4] = 0x0000006F;
    syms.TOP__riscv_axi_system__dmem.mem[0] = 0x0;

    tick(top);
    top->reset = 0;
    printf("TB: reset deasserted -- running test program...\n");

    for (int i = 0; i < 400; i++) tick(top);

    uint32_t x1 = syms.TOP__riscv_axi_system__cpu__rf.registers[1];
    uint32_t x2 = syms.TOP__riscv_axi_system__cpu__rf.registers[2];
    uint32_t d0 = syms.TOP__riscv_axi_system__dmem.mem[0];

    printf("\n=== RESULT ===\n");
    printf("x1     = 0x%08x  (expect 0x00000042)\n", x1);
    printf("x2     = 0x%08x  (expect 0x00000042)\n", x2);
    printf("DMEM[0]= 0x%08x  (expect 0x00000042)\n", d0);

    bool pass = (x1 == 0x42) && (x2 == 0x42) && (d0 == 0x42);
    if (pass) {
        printf("PASS: IF/MEM crossbar integration verified (two-tier system).\n");
    } else {
        printf("FAIL: unexpected value.\n");
    }

    top->final();
    delete top;
    return pass ? 0 : 1;
}
