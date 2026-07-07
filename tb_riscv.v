`timescale 1ns/1ps

module tb_riscv;

    reg clk;
    reg reset;
    integer cycle_count;

    riscv_top uut (
        .clk               (clk),
        .reset             (reset),
        .irq_i             (1'b0),
        .isr_vector_addr_i (32'b0),
        .nmi_i             (1'b0)
    );

    initial clk = 0;
    always #5 clk = ~clk;

    initial begin
        $dumpfile("riscv.vcd");
        $dumpvars(0, tb_riscv);

        cycle_count = 0;
        reset = 1;
        #20;
        reset = 0;

        // Monitor for io_valid signal and print output when asserted
        fork
            begin
                // Main simulation loop - run for max 100000 cycles
                while (cycle_count < 100000) begin
                    @(posedge clk);
                    cycle_count = cycle_count + 1;
                    if (uut.dmem.io_valid) begin
                        $display("OUTPUT: %0d", uut.dmem.io_out);
                    end
                end
                // Print final register values
                $display("=== Final Register Values ===");
                $display("x1 = %0d", uut.rf.registers[1]);
                $display("x2 = %0d", uut.rf.registers[2]);
                $display("x3 = %0d", uut.rf.registers[3]);
                $display("x4 = %0d", uut.rf.registers[4]);
                $display("x5 = %0d", uut.rf.registers[5]);
                $display("x6 = %0d", uut.rf.registers[6]);
                $display("x7 = %0d", uut.rf.registers[7]);
                $display("x8 = %0d", uut.rf.registers[8]);
                $display("x9 = %0d", uut.rf.registers[9]);
                $display("x10 = %0d", uut.rf.registers[10]);
                $finish;
            end
        join

    end

endmodule