// Language: Verilog 2001
`timescale 1ns/1ps

/*
 * riscv_core — single-cycle RV32I+M core with an external data-memory
 * interface.  Identical to riscv_top.v except:
 *   - data_mem is removed; its signals are exposed as ports instead.
 *   - core_stall input freezes the PC (and therefore the whole pipeline)
 *     while an AXI transaction is in flight.
 *   - Instruction fetch still uses the combinatorial instruction_mem ROM.
 */
module riscv_core (
    input  wire        clk,
    input  wire        reset,

    // Instruction fetch interface (drives axi_if_bridge)
    output wire [31:0] if_addr,          // = pc, the fetch address
    input  wire [31:0] if_instr,         // instruction returned by IF bridge

    // Data memory interface (drives axi_master_bridge)
    output wire        mem_read,
    output wire        mem_write,
    output wire [31:0] core_addr,        // effective address from ALU
    output wire [31:0] core_write_data,  // rs2 value
    input  wire [31:0] core_read_data,   // read data returned by bridge
    output wire [2:0]  core_funct3,      // funct3 for wstrb/byte-lane selection

    // Combined stall from top level: if_stall | mem_stall
    input  wire        core_stall        // 1 → hold PC and suppress reg write
);

    // Program Counter
    reg  [31:0] pc;
    wire [31:0] pc_next, pc_plus_4;
    wire [31:0] branch_target;
    wire        branch_taken;

    // Instruction comes from the external IF bridge (axi_if_bridge)
    wire [31:0] instruction = if_instr;
    wire [31:0] read_data1, read_data2;
    wire [31:0] alu_result;
    wire [31:0] write_back_data;
    wire [31:0] alu_b_input;
    wire        zero;

    // Control signals
    wire        reg_write, alu_src;
    wire        mem_to_reg, branch;
    wire [1:0]  alu_op;
    wire [3:0]  alu_ctrl;

    // Instruction fields
    wire [6:0]  opcode  = instruction[6:0];
    wire [4:0]  rd      = instruction[11:7];
    wire [2:0]  funct3  = instruction[14:12];
    wire [4:0]  rs1     = instruction[19:15];
    wire [4:0]  rs2     = instruction[24:20];
    wire [6:0]  funct7  = instruction[31:25];

    // Immediates
    wire [31:0] i_imm = {{20{instruction[31]}}, instruction[31:20]};
    wire [31:0] s_imm = {{20{instruction[31]}}, instruction[31:25], instruction[11:7]};
    wire [31:0] b_imm = {{20{instruction[31]}}, instruction[7], instruction[30:25], instruction[11:8], 1'b0};
    wire [31:0] j_imm = {{12{instruction[31]}}, instruction[19:12], instruction[20], instruction[30:21]};
    wire [31:0] u_imm = {instruction[31:12], 12'b0};

    // ALU control
    wire is_r_type = (opcode == 7'b0110011);
    wire is_sub    = is_r_type && (funct7[5] == 1'b1) && (funct3 == 3'b000);
    wire is_sra    = (funct7[5] == 1'b1) && (funct3 == 3'b101);
    wire is_m_type = (funct7 == 7'b0000001) && is_r_type;
    assign alu_ctrl =
        (alu_op == 2'b00) ? 4'b0000 :
        (alu_op == 2'b01) ? 4'b0001 :
        (is_m_type && funct3==3'b000) ? 4'b1001 :
        (is_m_type && funct3==3'b001) ? 4'b1010 :
        (is_m_type && funct3==3'b100) ? 4'b1011 :
        (is_m_type && funct3==3'b110) ? 4'b1100 :
        (funct3 == 3'b000 && is_sub)  ? 4'b0001 :
        (funct3 == 3'b000)            ? 4'b0000 :
        (funct3 == 3'b001)            ? 4'b0110 :
        (funct3 == 3'b010)            ? 4'b0101 :
        (funct3 == 3'b100)            ? 4'b0100 :
        (funct3 == 3'b101 && is_sra)  ? 4'b1000 :
        (funct3 == 3'b101)            ? 4'b0111 :
        (funct3 == 3'b110)            ? 4'b0011 :
        (funct3 == 3'b111)            ? 4'b0010 :
        4'b0000;

    wire is_store = (opcode == 7'b0100011);
    assign alu_b_input = alu_src ? (is_store ? s_imm : i_imm) : read_data2;

    wire is_jal_jalr = (opcode == 7'b1101111) || (opcode == 7'b1100111);
    wire is_auipc    = (opcode == 7'b0010111);
    wire is_lui      = (opcode == 7'b0110111);

    // Byte/halfword extraction for LB/LH/LBU/LHU/LW (funct3 field selects mode)
    // core_addr[1:0] is the byte offset within the aligned word returned by AXI.
    reg [31:0] load_extracted;
    always @(*) begin
        case (funct3)
            3'b000: case (alu_result[1:0])  // LB — sign-extended byte
                2'd0: load_extracted = {{24{core_read_data[7]}},  core_read_data[7:0]};
                2'd1: load_extracted = {{24{core_read_data[15]}}, core_read_data[15:8]};
                2'd2: load_extracted = {{24{core_read_data[23]}}, core_read_data[23:16]};
                2'd3: load_extracted = {{24{core_read_data[31]}}, core_read_data[31:24]};
            endcase
            3'b001: case (alu_result[1])    // LH — sign-extended halfword
                1'd0: load_extracted = {{16{core_read_data[15]}}, core_read_data[15:0]};
                1'd1: load_extracted = {{16{core_read_data[31]}}, core_read_data[31:16]};
            endcase
            3'b010: load_extracted = core_read_data;  // LW
            3'b100: case (alu_result[1:0])  // LBU — zero-extended byte
                2'd0: load_extracted = {24'b0, core_read_data[7:0]};
                2'd1: load_extracted = {24'b0, core_read_data[15:8]};
                2'd2: load_extracted = {24'b0, core_read_data[23:16]};
                2'd3: load_extracted = {24'b0, core_read_data[31:24]};
            endcase
            3'b101: case (alu_result[1])    // LHU — zero-extended halfword
                1'd0: load_extracted = {16'b0, core_read_data[15:0]};
                1'd1: load_extracted = {16'b0, core_read_data[31:16]};
            endcase
            default: load_extracted = core_read_data;
        endcase
    end

    wire [31:0] mem_data = mem_to_reg ? load_extracted : alu_result;
    assign write_back_data = is_jal_jalr ? pc_plus_4 :
                             is_auipc    ? (pc + u_imm) :
                             is_lui      ? u_imm :
                             mem_data;

    assign pc_plus_4     = pc + 4;
    assign branch_target =
        (opcode == 7'b1100111) ? ((read_data1 + i_imm) & ~32'h1) :
        (opcode == 7'b1101111) ? (pc + {j_imm[30:0], 1'b0}) :
        (pc + b_imm);

    wire beq_cond  = (funct3 == 3'b000) && zero;
    wire bne_cond  = (funct3 == 3'b001) && !zero;
    wire blt_cond  = (funct3 == 3'b100) && alu_result[31];
    wire bge_cond  = (funct3 == 3'b101) && !alu_result[31];
    wire bltu_cond = (funct3 == 3'b110) && alu_result[31];
    wire bgeu_cond = (funct3 == 3'b111) && !alu_result[31];

    assign branch_taken =
        (opcode == 7'b1101111) ? 1'b1 :
        (opcode == 7'b1100111) ? 1'b1 :
        (opcode == 7'b1100011 && (beq_cond|bne_cond|blt_cond|bge_cond|bltu_cond|bgeu_cond)) ? 1'b1 :
        1'b0;

    assign pc_next = (branch && branch_taken) ? branch_target : pc_plus_4;

    // PC: frozen when core_stall is asserted
    always @(posedge clk or posedge reset) begin
        if (reset)        pc <= 32'b0;
        else if (!core_stall) pc <= pc_next;
    end

    // External interfaces
    assign if_addr         = pc;          // IF bridge read address
    assign core_addr       = alu_result;  // MEM bridge effective address
    assign core_write_data = read_data2;  // MEM bridge write data
    assign core_funct3     = funct3;      // byte-lane selection for bridge wstrb
    // mem_read and mem_write come directly from the control unit (see below)

    control_unit cu (
        .opcode     (opcode),
        .reg_write  (reg_write),
        .alu_src    (alu_src),
        .mem_read   (mem_read),
        .mem_write  (mem_write),
        .mem_to_reg (mem_to_reg),
        .branch     (branch),
        .alu_op     (alu_op)
    );

    register_file rf (
        .clk        (clk),
        // Suppress writes while the pipeline is stalled: the same instruction
        // keeps presenting reg_write=1, but the loaded value isn't valid yet.
        .reg_write  (reg_write & !core_stall),
        .rs1        (rs1),
        .rs2        (rs2),
        .rd         (rd),
        .write_data (write_back_data),
        .read_data1 (read_data1),
        .read_data2 (read_data2)
    );

    alu alu_unit (
        .a        (read_data1),
        .b        (alu_b_input),
        .alu_ctrl (alu_ctrl),
        .result   (alu_result),
        .zero     (zero)
    );

endmodule
