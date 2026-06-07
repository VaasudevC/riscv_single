`timescale 1ns/1ps

module instruction_mem (
    input  wire [31:0] addr,         // program counter value
    output wire [31:0] instruction   // 32-bit instruction fetched
);

    // 1024 words of instruction memory
    reg [31:0] mem [1023:0];

    // Load program from hex file
    initial begin
        $readmemh("program.hex", mem);
    end

    // Word-aligned fetch — divide byte address by 4
    assign instruction = mem[addr[31:2]];

endmodule