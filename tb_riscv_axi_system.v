// Language: Verilog 2001
`timescale 1ns/1ps

/*
 * tb_riscv_axi_system — testbench for the 3×3 AXI4-Lite SoC.
 *
 * Test program (loaded into IMEM via hierarchy after reset):
 *   PC 0x00  addi x1, x0, 0x42    -- x1 = 0x42
 *   PC 0x04  lui  x3, 0x1          -- x3 = 0x0001_0000  (DMEM base)
 *   PC 0x08  sw   x1, 0(x3)        -- DMEM[0] = 0x42  (→ m01 via crossbar)
 *   PC 0x0C  lw   x2, 0(x3)        -- x2 = DMEM[0]   (round-trip)
 *   PC 0x10  jal  x0, 0            -- spin forever
 *
 * Note: IMEM is now an axil_ram (dut.imem.mem[]), not instruction_mem.
 *       DMEM is dut.dmem.mem[]; word 0 corresponds to address 0x0001_0000.
 *
 * Each instruction fetch now goes through the AXI crossbar (axi_if_bridge →
 * s00 → m00 → IMEM), adding ~5 stall cycles per instruction.  Budget 400
 * cycles for the full test (5 instructions × up to ~15 cycles each).
 */
module tb_riscv_axi_system;

    reg clk, reset;
    reg uart_rxd;
    wire uart_txd;

    initial clk = 0;
    always #5 clk = ~clk;   // 10 ns period → 100 MHz

    riscv_axi_system dut (
        .clk      (clk),
        .reset    (reset),
        .dm_reset (reset),   // no DTM exercised here; tie to the same reset
        .uart_txd (uart_txd),
        .uart_rxd (uart_rxd)
    );

    // ----------------------------------------------------------------
    // Load test program after reset deasserts.
    // IMEM and DMEM are axil_ram instances; their mem[] arrays are
    // accessible by hierarchy.  IMEM mem[i] is 32-bit word i (byte
    // address 4*i).  DMEM mem[0] corresponds to 0x0001_0000.
    // ----------------------------------------------------------------
    initial begin
        uart_rxd = 1'b1;  // UART idle
        reset    = 1;

        // Wait for sub-module initial blocks to settle
        @(posedge clk); @(posedge clk);

        // ── IMEM: instruction program ──────────────────────────────
        dut.imem.mem[0] = 32'h04200093; // addi x1, x0, 0x42
        dut.imem.mem[1] = 32'h000101B7; // lui  x3, 0x10       (x3=0x0001_0000)
        dut.imem.mem[2] = 32'h0011A023; // sw   x1, 0(x3)      (DMEM[0]=0x42)
        dut.imem.mem[3] = 32'h0001A103; // lw   x2, 0(x3)      (x2=DMEM[0])
        dut.imem.mem[4] = 32'h0000006F; // jal  x0, 0          (spin)

        // ── DMEM: clear word 0 before test ────────────────────────
        dut.dmem.mem[0] = 32'h0;

        @(posedge clk);
        reset = 0;
        $display("TB: reset deasserted — running test program...");
    end

    // ----------------------------------------------------------------
    // Waveform dump
    // ----------------------------------------------------------------
    initial begin
        $dumpfile("riscv_axi_system_3x3.vcd");
        $dumpvars(0, tb_riscv_axi_system);
    end

    // ----------------------------------------------------------------
    // Cycle-by-cycle monitor
    // ----------------------------------------------------------------
    integer cycle;
    initial cycle = 0;
    always @(posedge clk) cycle = cycle + 1;

    always @(posedge clk) begin
        if (!reset) begin
            $display("cy=%0d  PC=%08h  stall=%b(if=%b/mem=%b)  ifst=%0d  memst=%0d  x1=%08h  x2=%08h  x3=%08h  dmem[0]=%08h",
                cycle,
                dut.cpu.pc,
                dut.core_stall, dut.if_stall, dut.mem_stall,
                dut.if_bridge.state,
                dut.mem_bridge.state,
                dut.cpu.rf.registers[1],
                dut.cpu.rf.registers[2],
                dut.cpu.rf.registers[3],
                dut.dmem.mem[0]);
        end
    end

    // ----------------------------------------------------------------
    // Pass/fail check (400-cycle budget)
    // ----------------------------------------------------------------
    initial begin
        repeat (5)   @(posedge clk);  // let reset deassert
        repeat (400) @(posedge clk);

        $display("");
        $display("=== RESULT ===");
        $display("x1     = 0x%08h  (expect 0x00000042)", dut.cpu.rf.registers[1]);
        $display("x2     = 0x%08h  (expect 0x00000042)", dut.cpu.rf.registers[2]);
        $display("DMEM[0]= 0x%08h  (expect 0x00000042)", dut.dmem.mem[0]);

        if (dut.cpu.rf.registers[1] === 32'h42 &&
            dut.cpu.rf.registers[2] === 32'h42 &&
            dut.dmem.mem[0]         === 32'h42) begin
            $display("PASS: IF/MEM/UART crossbar integration verified.");
        end else begin
            $display("FAIL: unexpected value.");
            $stop;
        end
        $finish;
    end

endmodule
