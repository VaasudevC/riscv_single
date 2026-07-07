// Language: Verilog 2001
`timescale 1ns/1ps

/*
 * tb_uart_axi — testbench that runs UART.C compiled to uart_program.hex.
 *
 * The program calls print_string("Hello AXI SoC!\n") via memory-mapped UART
 * registers at 0x1000_0000 (TX_DATA) and 0x1000_0008 (STATUS).
 *
 * Byte capture strategy:
 *   Monitor dut.uart0.s_axis_tvalid & dut.uart0.s_axis_tready — this fires
 *   exactly once per byte when the UART TX accepts a byte for serialisation.
 *   Much faster than decoding the serial bit stream.
 *
 * Prescale backdoor:
 *   The default prescale of 868 (100 MHz / 115200) would make each byte take
 *   8680 simulation cycles.  We force prescale_reg = 4 after reset so each
 *   byte takes 40 cycles, keeping the simulation under 100 K cycles.
 */
module tb_uart_axi;

    reg  clk, reset;
    reg  uart_rxd;
    wire uart_txd;

    initial clk = 0;
    always #5 clk = ~clk;   // 10 ns — 100 MHz

    riscv_axi_system dut (
        .clk      (clk),
        .reset    (reset),
        .dm_reset (reset),   // no DTM exercised here; tie to the same reset
        .uart_txd (uart_txd),
        .uart_rxd (uart_rxd)
    );

    // ── Load program & set fast prescale ──────────────────────────────────────
    initial begin
        uart_rxd = 1'b1;  // idle line
        reset    = 1;
        @(posedge clk); @(posedge clk);

        // Load compiled program into IMEM
        $readmemh("uart_program.hex", dut.imem.mem);

        @(posedge clk);
        reset = 0;

        // Backdoor: speed up UART to prescale=4 (40 cycles/byte at 100 MHz)
        // so the simulation finishes quickly.  Do this one cycle after reset
        // deasserts so the uart_axil reset block has already run.
        @(posedge clk);
        dut.uart0.prescale_reg = 16'd4;

        $display("TB: reset released, prescale forced to 4 — running UART.C ...");
    end

    // ── Waveform dump ──────────────────────────────────────────────────────────
    initial begin
        $dumpfile("riscv_axi_system_3x3.vcd");
        $dumpvars(0, tb_uart_axi);
    end

    // ── Byte capture via AXI-Stream handshake inside uart_axil ───────────────
    // s_axis_tvalid is set by uart_axil when SW to TX_DATA fires.
    // s_axis_tready is asserted by uart.v TX engine when it can accept.
    // Their AND fires exactly once per character.
    reg [7:0] rx_buf [0:63];   // captured bytes
    integer   rx_count;
    initial   rx_count = 0;

    always @(posedge clk) begin
        if (!reset && dut.uart0.s_axis_tvalid && dut.uart0.s_axis_tready) begin
            rx_buf[rx_count] = dut.uart0.s_axis_tdata;
            $display("cy=%0d  TX byte[%0d] = 0x%02h  '%c'",
                     $time/10, rx_count,
                     dut.uart0.s_axis_tdata,
                     (dut.uart0.s_axis_tdata >= 8'h20 && dut.uart0.s_axis_tdata <= 8'h7e)
                         ? dut.uart0.s_axis_tdata : 8'h2e);
            rx_count = rx_count + 1;
        end
    end

    // ── Pass/fail after 100 K cycles ─────────────────────────────────────────
    localparam EXPECTED_LEN = 15;  // "Hello AXI SoC!\n"
    // Expected string as individual bytes
    reg [7:0] expected [0:EXPECTED_LEN-1];
    initial begin
        expected[ 0] = "H"; expected[ 1] = "e"; expected[ 2] = "l";
        expected[ 3] = "l"; expected[ 4] = "o"; expected[ 5] = " ";
        expected[ 6] = "A"; expected[ 7] = "X"; expected[ 8] = "I";
        expected[ 9] = " "; expected[10] = "S"; expected[11] = "o";
        expected[12] = "C"; expected[13] = "!"; expected[14] = 8'h0A; // '\n'
    end

    integer i;
    integer pass;
    initial begin
        repeat (6) @(posedge clk);   // let reset deassert
        repeat (100000) @(posedge clk);

        $display("");
        $display("=== UART TX RESULT ===");
        $display("Received %0d bytes", rx_count);

        pass = 1;
        if (rx_count < EXPECTED_LEN) begin
            $display("FAIL: only %0d of %0d bytes received.", rx_count, EXPECTED_LEN);
            pass = 0;
        end else begin
            for (i = 0; i < EXPECTED_LEN; i = i + 1) begin
                if (rx_buf[i] !== expected[i]) begin
                    $display("FAIL at byte %0d: got 0x%02h expected 0x%02h",
                             i, rx_buf[i], expected[i]);
                    pass = 0;
                end
            end
        end

        if (pass) begin
            $display("PASS: UART transmitted \"Hello AXI SoC!\\n\" correctly.");
        end else begin
            $display("FAIL: unexpected UART output.");
            $stop;
        end
        $finish;
    end

endmodule
