`timescale 1ns/1ps

module riscv_top (
    input wire clk,
    input wire reset,

    // Interrupt vectoring — kept aligned with riscv_core.v's port additions
    // (see that file's header comment for the priority/semantics; this
    // legacy standalone core has no external instantiation site yet that
    // drives these, so all three tie to inactive defaults at every current
    // call site, same as reset behaves identically whether or not a caller
    // exercises it).
    input wire        irq_i,
    input wire [31:0] isr_vector_addr_i,
    input wire        nmi_i
);

    // Program Counter
    reg  [31:0] pc;
    wire [31:0] pc_next, pc_plus_4;
    wire [31:0] branch_target;
    wire branch_taken;

    // Internal wires connecting all modules
    wire [31:0] instruction;
    wire [31:0] read_data1, read_data2;
    wire [31:0] alu_result;
    wire [31:0] mem_read_data;
    wire [31:0] write_back_data;
    wire [31:0] alu_b_input;
    wire        zero;

    // Control signals
    wire        reg_write, alu_src, mem_read;
    wire        mem_write, mem_to_reg, branch;
    wire [1:0]  alu_op;
    wire [3:0]  alu_ctrl;

    // Instruction fields
    wire [6:0]  opcode  = instruction[6:0];
    wire [4:0]  rd      = instruction[11:7];
    wire [2:0]  funct3  = instruction[14:12];
    wire [4:0]  rs1     = instruction[19:15];
    wire [4:0]  rs2     = instruction[24:20];
    wire [6:0]  funct7  = instruction[31:25];

    // Immediate value extraction
    wire [31:0] i_imm = {{20{instruction[31]}}, instruction[31:20]};
    // S-type: imm[11:5|4:0] = instr[31:25|11:7]
    wire [31:0] s_imm = {{20{instruction[31]}}, instruction[31:25], instruction[11:7]};
    // B-type: imm[12|10:5|4:1|11] = instr[31|30:25|11:8|7], with bit 0 = 0
    wire [31:0] b_imm = {{20{instruction[31]}}, instruction[7], instruction[30:25], instruction[11:8], 1'b0};
    wire [31:0] j_imm = {{12{instruction[31]}}, instruction[19:12], instruction[20], instruction[30:21]};
    // U-type: upper 20 bits placed at [31:12]
    wire [31:0] u_imm = {instruction[31:12], 12'b0};

    // ALU control logic — full RV32I decode
    wire is_r_type = (opcode == 7'b0110011);
    wire is_sub    = is_r_type && (funct7[5] == 1'b1) && (funct3 == 3'b000);
    wire is_sra    = (funct7[5] == 1'b1) && (funct3 == 3'b101);
    wire is_m_type = (funct7 == 7'b0000001) && is_r_type;
    assign alu_ctrl =
        (alu_op == 2'b00) ? 4'b0000 :        // ADD (LOAD/STORE address)
        (alu_op == 2'b01) ? 4'b0001 :        // SUB (BRANCH comparison)
        // ── M-extension ──────────────────────
    (is_m_type && funct3==3'b000) ? 4'b1001 : // MUL
    (is_m_type && funct3==3'b001) ? 4'b1010 : // MULH
    (is_m_type && funct3==3'b100) ? 4'b1011 : // DIV
    (is_m_type && funct3==3'b110) ? 4'b1100 : // REM
        (funct3 == 3'b000 && is_sub) ? 4'b0001 :  // SUB  (R-type only)
        (funct3 == 3'b000)           ? 4'b0000 :  // ADD
        (funct3 == 3'b001)           ? 4'b0110 :  // SLL / SLLI
        (funct3 == 3'b010)           ? 4'b0101 :  // SLT / SLTI
        (funct3 == 3'b100)           ? 4'b0100 :  // XOR / XORI
        (funct3 == 3'b101 && is_sra) ? 4'b1000 :  // SRA / SRAI
        (funct3 == 3'b101)           ? 4'b0111 :  // SRL / SRLI
        (funct3 == 3'b110)           ? 4'b0011 :  // OR  / ORI
        (funct3 == 3'b111)           ? 4'b0010 :  // AND / ANDI
        4'b0000;

    // ALU B input: stores use S-type immediate for address offset, others use I-type
    wire is_store = (opcode == 7'b0100011);
    assign alu_b_input = alu_src ? (is_store ? s_imm : i_imm) : read_data2;

    // Writeback mux: select between PC+4, AUIPC, LUI, memory, and ALU result
    wire is_jal_jalr = (opcode == 7'b1101111) || (opcode == 7'b1100111);
    wire is_auipc    = (opcode == 7'b0010111);
    wire is_lui      = (opcode == 7'b0110111);
    wire [31:0] mem_data = mem_to_reg ? mem_read_data : alu_result;
    assign write_back_data = is_jal_jalr ? pc_plus_4 :
                             is_auipc    ? (pc + u_imm) :
                             is_lui      ? u_imm :
                             mem_data;

    // Branch target computation
    assign pc_plus_4 = pc + 4;
    assign branch_target = (opcode == 7'b1100111) ? ((read_data1 + i_imm) & ~32'h1) :  // JALR: clear LSB
                           (opcode == 7'b1101111) ? (pc + {j_imm[30:0], 1'b0}) :        // JAL
                           (pc + b_imm);  // B-type

    // Branch condition evaluation (for branch instructions, compare based on funct3)
    // For signed branches (BLT, BGE), we check the sign bit of (rs1 - rs2)
    // For unsigned branches (BLTU, BGEU), same logic works (sign bit is most significant bit comparison)
    wire beq_cond  = (funct3 == 3'b000) && (zero == 1'b1);              // BEQ: rs1 == rs2
    wire bne_cond  = (funct3 == 3'b001) && (zero == 1'b0);              // BNE: rs1 != rs2
    wire blt_cond  = (funct3 == 3'b100) && (alu_result[31] == 1'b1);    // BLT: rs1 < rs2 (signed)
    wire bge_cond  = (funct3 == 3'b101) && (alu_result[31] == 1'b0);    // BGE: rs1 >= rs2 (signed)
    wire bltu_cond = (funct3 == 3'b110) && (alu_result[31] == 1'b1);    // BLTU: rs1 < rs2 (unsigned)
    wire bgeu_cond = (funct3 == 3'b111) && (alu_result[31] == 1'b0);    // BGEU: rs1 >= rs2 (unsigned)

    assign branch_taken = (opcode == 7'b1101111) ? 1'b1 :  // JAL - always taken
                          (opcode == 7'b1100111) ? 1'b1 :  // JALR - always taken
                          (opcode == 7'b1100011 && (beq_cond | bne_cond | blt_cond | bge_cond | bltu_cond | bgeu_cond)) ? 1'b1 :
                          1'b0;

    // See riscv_core.v's matching comment for why 0x0000_0008 is safe to
    // use as a fixed NMI vector in this design.
    localparam [31:0] NmiVectorAddr = 32'h0000_0008;

    wire [31:0] normal_pc_next = (branch && branch_taken) ? branch_target : pc_plus_4;
    assign pc_next = nmi_i ? NmiVectorAddr :
                     irq_i ? isr_vector_addr_i :
                     normal_pc_next;

    // PC update
    always @(posedge clk or posedge reset) begin
        if (reset)
            pc <= 32'b0;
        else
            pc <= pc_next;
    end

    // Module instantiations
    instruction_mem imem (
        .addr        (pc),
        .instruction (instruction)
    );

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
        // See riscv_core.v's matching comment: suppress the write when an
        // interrupt/NMI redirect is being taken this cycle.
        .reg_write  (reg_write & !irq_i & !nmi_i),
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

    data_mem dmem (
        .clk        (clk),
        .mem_read   (mem_read),
        .mem_write  (mem_write),
        .addr       (alu_result),
        .write_data (read_data2),
        .read_data  (mem_read_data),
        .io_out     (),
        .io_valid   ()
    );

endmodule
