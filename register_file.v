`timescale 1ns/1ps

module register_file (
    input  wire        clk,
    input  wire        reg_write,   // 1 = write enabled
    input  wire [4:0]  rs1,         // source register 1 address
    input  wire [4:0]  rs2,         // source register 2 address
    input  wire [4:0]  rd,          // destination register address
    input  wire [31:0] write_data,  // data to write
    output wire [31:0] read_data1,  // data from rs1
    output wire [31:0] read_data2   // data from rs2
);
/* verilator public_module */
// Prevents Verilator from inlining this module away, so the C++ harnesses
// can reach `top->cpu->rf->registers[n]`. No effect on any other tool.

    // 32 registers, each 32 bits wide
    // `verilator public` exposes this to C++ testbench harnesses for
    // result-checking (mirrors the existing iverilog testbenches' Verilog
    // hierarchical reference dut.cpu.rf.registers[n]); no effect on any
    // other tool.
    reg [31:0] registers [31:0] /* verilator public */;

    // x0 is hardwired to zero in RISC-V — initialize all to 0
    integer i;
    initial begin
        for (i = 0; i < 32; i = i + 1)
            registers[i] = 32'b0;
    end

    // Read — purely combinational, no clock needed
    assign read_data1 = (rs1 == 5'b0) ? 32'b0 : registers[rs1];
    assign read_data2 = (rs2 == 5'b0) ? 32'b0 : registers[rs2];

    // Write — only on rising clock edge, only if reg_write is high
    always @(posedge clk) begin
        if (reg_write && rd != 5'b0)
            registers[rd] <= write_data;
    end

endmodule