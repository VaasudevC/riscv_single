// Verilator-native replica of tb_uart_axi.v's UART TX regression (same
// program, same byte-capture strategy, same expected string) — written
// because Verilator can't run the original @(posedge clk)-based Verilog
// testbench; see sim_axi_regress.cpp / architecture doc "Known Deviations".
#include "Vriscv_axi_system.h"
#include "Vriscv_axi_system__Syms.h"
#include "verilated.h"
#include <cstdio>
#include <fstream>
#include <string>

static void tick(Vriscv_axi_system* top) {
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Vriscv_axi_system* top = new Vriscv_axi_system;
    auto& syms = *top->__VlSymsp;

    top->reset    = 1;
    top->dm_reset = 1;   // DTM not exercised here; tie to the same reset
    top->uart_rxd = 1;
    top->tck_i    = 0;
    top->tms_i    = 0;
    top->trst_ni  = 0;
    top->td_i     = 0;
    top->clk      = 0;
    top->eval();

    tick(top);
    tick(top);

    // Load uart_program.hex (plain hex words, one per line) into IMEM —
    // same file the existing Makefile's `axi-uart` target compiles from
    // UART.C.
    std::ifstream hexfile("uart_program.hex");
    if (!hexfile) {
        fprintf(stderr, "FAIL: could not open uart_program.hex\n");
        return 1;
    }
    std::string line;
    int word = 0;
    while (std::getline(hexfile, line)) {
        if (line.empty()) continue;
        syms.TOP__riscv_axi_system__imem.mem[word++] = (uint32_t)strtoul(line.c_str(), nullptr, 16);
    }

    tick(top);
    top->reset = 0;

    // Backdoor: speed up UART to prescale=4, same as tb_uart_axi.v.
    tick(top);
    syms.TOP__riscv_axi_system__uart0.prescale_reg = 4;

    printf("TB: reset released, prescale forced to 4 -- running UART.C ...\n");

    uint8_t rx_buf[64];
    int rx_count = 0;
    bool prev_fire = false;

    for (int cy = 0; cy < 100000; cy++) {
        tick(top);
        bool fire = syms.TOP__riscv_axi_system__uart0.s_axis_tvalid &&
                    syms.TOP__riscv_axi_system__uart0.s_axis_tready;
        if (fire && rx_count < 64) {
            uint8_t b = syms.TOP__riscv_axi_system__uart0.s_axis_tdata;
            rx_buf[rx_count] = b;
            printf("cy=%d  TX byte[%d] = 0x%02x  '%c'\n", cy, rx_count, b,
                   (b >= 0x20 && b <= 0x7e) ? (char)b : '.');
            rx_count++;
        }
    }

    static const char* expected = "Hello AXI SoC!\n";
    const int EXPECTED_LEN = 15;

    printf("\n=== UART TX RESULT ===\n");
    printf("Received %d bytes\n", rx_count);

    bool pass = true;
    if (rx_count < EXPECTED_LEN) {
        printf("FAIL: only %d of %d bytes received.\n", rx_count, EXPECTED_LEN);
        pass = false;
    } else {
        for (int i = 0; i < EXPECTED_LEN; i++) {
            if (rx_buf[i] != (uint8_t)expected[i]) {
                printf("FAIL at byte %d: got 0x%02x expected 0x%02x\n", i, rx_buf[i], (uint8_t)expected[i]);
                pass = false;
            }
        }
    }

    if (pass) printf("PASS: UART transmitted \"Hello AXI SoC!\\n\" correctly.\n");
    else      printf("FAIL: unexpected UART output.\n");

    top->final();
    delete top;
    return pass ? 0 : 1;
}
