// Language: Verilog 2001
`timescale 1ns/1ps

/*
 * axi_if_bridge — AXI4-Lite read-only master for instruction fetch.
 *
 * Presents the program counter (pc) as an AXI read address and returns the
 * fetched instruction to the core.  Asserts if_stall while a fetch is in
 * flight so the core's PC is frozen.
 *
 * Three-state FSM:
 *   FETCH   — send AR request for current pc
 *   WAIT_R  — wait for AR accept and R data (handled independently)
 *   VALID   — instruction available; deassert if_stall
 *             transition back to FETCH when mem_stall deasserts
 *             (mem_stall=0 means the pipeline can advance, i.e. PC will move)
 *
 * Timing note:
 *   VALID→FETCH transition happens at the same clock edge as the PC update in
 *   riscv_core (both triggered by core_stall=0 = !if_stall & !mem_stall).
 *   In the following cycle (FETCH state) pc already holds the new address, so
 *   the AR request is launched for the correct next instruction.
 *   This costs 1 idle cycle per instruction — acceptable for the class design.
 */
module axi_if_bridge (
    input  wire        clk,
    input  wire        reset,

    // Core side
    input  wire [31:0] pc,            // current program counter
    output reg  [31:0] instruction,   // fetched instruction
    output wire        if_stall,      // 1 = core must wait
    input  wire        mem_stall,     // 1 = MEM bridge is busy

    // AXI4-Lite read-only master (AR + R channels only)
    output reg  [31:0] araddr,
    output reg         arvalid,
    input  wire        arready,
    input  wire [31:0] rdata,
    input  wire [1:0]  rresp,
    input  wire        rvalid,
    output reg         rready
);

    localparam FETCH  = 2'd0;
    localparam WAIT_R = 2'd1;
    localparam VALID  = 2'd2;

    reg [1:0] state;

    // Stall while instruction is not yet valid
    assign if_stall = (state != VALID);

    always @(posedge clk or posedge reset) begin
        if (reset) begin
            state       <= FETCH;
            araddr      <= 32'b0;
            arvalid     <= 1'b0;
            rready      <= 1'b0;
            instruction <= 32'h0000_006F; // JAL x0,0 — safe stall instruction
        end else begin
            case (state)
                FETCH: begin
                    // Launch AR for the current PC (which already reflects
                    // the advanced PC value after the previous VALID→FETCH edge)
                    araddr  <= pc;
                    arvalid <= 1'b1;
                    rready  <= 1'b1;
                    state   <= WAIT_R;
                end

                WAIT_R: begin
                    // Complete AR handshake
                    if (arvalid && arready) arvalid <= 1'b0;
                    // Latch instruction when R arrives
                    if (rvalid && rready) begin
                        instruction <= rdata;
                        rready      <= 1'b0;
                        state       <= VALID;
                    end
                end

                VALID: begin
                    // When mem_stall=0, core_stall=0 and PC will advance.
                    // Transition to FETCH so we can start the next fetch.
                    // (PC update in riscv_core and this state transition both
                    //  occur at the same rising edge.)
                    if (!mem_stall) state <= FETCH;
                end

                default: state <= FETCH;
            endcase
        end
    end

endmodule
