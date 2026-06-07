`timescale 1ns/1ps

module control_unit (
    input  wire [6:0] opcode,      // bits [6:0] of instruction
    output reg        reg_write,   // write to register file?
    output reg        alu_src,     // ALU input B: 0=register, 1=immediate
    output reg        mem_read,    // read data memory?
    output reg        mem_write,   // write data memory?
    output reg        mem_to_reg,  // writeback: 0=ALU result, 1=memory data
    output reg        branch,      // is this a branch instruction?
    output reg  [1:0] alu_op       // hint to ALU control
);

    // RISC-V opcode definitions
    parameter R_TYPE = 7'b0110011;  // add, sub, and, or, xor
    parameter I_TYPE = 7'b0010011;  // addi, andi, ori
    parameter LOAD   = 7'b0000011;  // lw
    parameter STORE  = 7'b0100011;  // sw
    parameter BRANCH = 7'b1100011;  // beq, bne, blt, bge
    parameter JAL    = 7'b1101111;  // jal
    parameter JALR   = 7'b1100111;  // jalr
    parameter LUI    = 7'b0110111;  // lui
    parameter AUIPC  = 7'b0010111;  // auipc

    always @(*) begin
        // Safe defaults — everything off
        reg_write  = 0;
        alu_src    = 0;
        mem_read   = 0;
        mem_write  = 0;
        mem_to_reg = 0;
        branch     = 0;
        alu_op     = 2'b00;

        case (opcode)
            R_TYPE: begin
                reg_write  = 1;   // yes, write result back
                alu_src    = 0;   // B input comes from register
                mem_to_reg = 0;   // writeback from ALU, not memory
                alu_op     = 2'b10; // ALU does R-type operation
            end
            I_TYPE: begin
                reg_write  = 1;
                alu_src    = 1;   // B input is immediate value
                mem_to_reg = 0;
                alu_op     = 2'b10;
            end
            LOAD: begin
                reg_write  = 1;
                alu_src    = 1;   // address = base + offset (immediate)
                mem_read   = 1;   // yes, read from data memory
                mem_to_reg = 1;   // writeback comes from memory, not ALU
                alu_op     = 2'b00; // ALU just does addition for address
            end
            STORE: begin
                reg_write  = 0;   // no writeback — we're storing
                alu_src    = 1;
                mem_write  = 1;   // yes, write to data memory
                alu_op     = 2'b00;
            end
            BRANCH: begin
                branch     = 1;   // yes, this might change the PC
                alu_src    = 0;   // compare two registers
                alu_op     = 2'b01; // ALU subtracts to compare
            end
            JAL: begin
                reg_write  = 1;   // yes, write PC+4 to rd
                branch     = 1;   // unconditional jump
                alu_src    = 1;   // immediate contains offset
                alu_op     = 2'b00; // ALU adds PC + immediate
            end
            JALR: begin
                reg_write  = 1;   // yes, write PC+4 to rd
                branch     = 1;   // unconditional jump
                alu_src    = 1;   // immediate contains offset
                alu_op     = 2'b00; // ALU adds rs1 + immediate
            end
            LUI: begin
                reg_write  = 1;   // write u_imm to rd (handled in writeback mux)
            end
            AUIPC: begin
                reg_write  = 1;   // write pc+u_imm to rd (handled in writeback mux)
            end
            default: begin
                // all signals stay at safe defaults
            end
        endcase
    end

endmodule