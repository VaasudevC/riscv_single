`timescale 1ns/1ps

module alu (
    input  wire [31:0] a,        // first operand
    input  wire [31:0] b,        // second operand
    input  wire [3:0]  alu_ctrl, // what operation to do
    output reg  [31:0] result,   // output
    output wire        zero      // 1 if result is 0 (used for branches)
);

    assign zero = (result == 32'b0);

    always @(*) begin
        case (alu_ctrl)
            4'b0000: result = a + b;                            // ADD
            4'b0001: result = a - b;                            // SUB
            4'b0010: result = a & b;                            // AND
            4'b0011: result = a | b;                            // OR
            4'b0100: result = a ^ b;                            // XOR
            4'b0101: result = ($signed(a) < $signed(b)) ? 1 : 0; // SLT (signed)
            4'b0110: result = a << b[4:0];                      // SLL
            4'b0111: result = a >> b[4:0];                      // SRL (logical)
            4'b1000: result = $signed(a) >>> b[4:0];            // SRA (arithmetic)
            default: result = 32'b0;
        endcase
    end

endmodule

