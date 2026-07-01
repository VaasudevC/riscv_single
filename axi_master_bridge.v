// Language: Verilog 2001
`timescale 1ns/1ps

/*
 * AXI4-Lite master bridge — connects a single-cycle RISC-V core to an
 * AXI4-Lite bus.  Drives core_stall high for the full duration of every
 * AXI transaction so the PC freezes, then releases stall for exactly one
 * cycle so the register-file write-back can commit before the PC advances.
 *
 * Five-state FSM: IDLE → WRITE_ADDR → WRITE_RESP
 *                 IDLE → READ_ADDR  → READ_DATA
 *
 * Stall logic (combinatorial):
 *   core_stall = (state != IDLE)              -- mid-transaction
 *              | ((mem_read|mem_write) & !txn_done) -- setup cycle before FSM leaves IDLE
 *
 * txn_done is a one-cycle pulse set when the FSM returns to IDLE after
 * completing a transaction.  While it is high the bridge ignores mem_read/
 * mem_write so no second transaction fires during the writeback cycle.
 *
 * AW and W handshakes are tracked independently (aw_done_r / w_done_r)
 * because the crossbar pipeline may accept them in different cycles.
 */
module axi_master_bridge (
    input  wire        clk,
    input  wire        reset,

    // Core side
    input  wire        mem_read,
    input  wire        mem_write,
    input  wire [31:0] core_addr,
    input  wire [31:0] core_write_data,
    input  wire [2:0]  core_funct3,      // funct3[1:0]: 00=SB 01=SH 10=SW
    output reg  [31:0] core_read_data,
    output wire        core_stall,

    // AXI4-Lite master — Write Address Channel
    output reg  [31:0] awaddr,
    output reg         awvalid,
    input  wire        awready,

    // Write Data Channel
    output reg  [31:0] wdata,
    output reg  [3:0]  wstrb,
    output reg         wvalid,
    input  wire        wready,

    // Write Response Channel
    input  wire [1:0]  bresp,
    input  wire        bvalid,
    output reg         bready,

    // Read Address Channel
    output reg  [31:0] araddr,
    output reg         arvalid,
    input  wire        arready,

    // Read Data Channel
    input  wire [31:0] rdata,
    input  wire [1:0]  rresp,
    input  wire        rvalid,
    output reg         rready
);

    localparam IDLE       = 3'd0;
    localparam WRITE_ADDR = 3'd1;
    localparam WRITE_RESP = 3'd2;
    localparam READ_ADDR  = 3'd3;
    localparam READ_DATA  = 3'd4;

    reg [2:0] state;
    reg       txn_done;
    reg       aw_done_r, w_done_r;

    // Combinatorial stall:
    //   - Asserted for all non-IDLE states (mid-transaction).
    //   - Also asserted in IDLE when a new memory op appears but the previous
    //     transaction's done-pulse hasn't expired yet (prevents PC from
    //     advancing before the FSM has latched the address/data).
    assign core_stall = (state != IDLE) | ((mem_read | mem_write) & ~txn_done);

    always @(posedge clk or posedge reset) begin
        if (reset) begin
            state          <= IDLE;
            txn_done       <= 1'b0;
            aw_done_r      <= 1'b0;
            w_done_r       <= 1'b0;
            awaddr         <= 32'b0;
            awvalid        <= 1'b0;
            wdata          <= 32'b0;
            wstrb          <= 4'b0;
            wvalid         <= 1'b0;
            bready         <= 1'b0;
            araddr         <= 32'b0;
            arvalid        <= 1'b0;
            rready         <= 1'b0;
            core_read_data <= 32'b0;
        end else begin
            // txn_done auto-clears every cycle; overridden below when needed.
            txn_done <= 1'b0;

            case (state)
                IDLE: begin
                    aw_done_r <= 1'b0;
                    w_done_r  <= 1'b0;
                    if (!txn_done && mem_write) begin
                        awaddr  <= core_addr;
                        awvalid <= 1'b1;
                        // Replicate sub-word data into all byte lanes so the
                        // wstrb mask selects only the correct lane(s).
                        // SB: replicate byte × 4;  SH: replicate half × 2;  SW: as-is.
                        case (core_funct3[1:0])
                            2'b00: begin  // SB
                                wdata <= {4{core_write_data[7:0]}};
                                wstrb <= 4'b0001 << core_addr[1:0];
                            end
                            2'b01: begin  // SH
                                wdata <= {2{core_write_data[15:0]}};
                                wstrb <= core_addr[1] ? 4'b1100 : 4'b0011;
                            end
                            default: begin  // SW
                                wdata <= core_write_data;
                                wstrb <= 4'b1111;
                            end
                        endcase
                        wvalid  <= 1'b1;
                        state   <= WRITE_ADDR;
                    end else if (!txn_done && mem_read) begin
                        araddr  <= core_addr;
                        arvalid <= 1'b1;
                        rready  <= 1'b1;
                        state   <= READ_ADDR;
                    end
                end

                WRITE_ADDR: begin
                    // Track AW and W handshakes independently — the crossbar
                    // pipeline (M_AW_REG_TYPE=1, M_W_REG_TYPE=2) may ack them
                    // in different cycles.
                    if (awvalid && awready) begin
                        awvalid   <= 1'b0;
                        aw_done_r <= 1'b1;
                    end
                    if (wvalid && wready) begin
                        wvalid   <= 1'b0;
                        w_done_r <= 1'b1;
                    end
                    // Advance only when BOTH channels have been accepted.
                    // The combinatorial look-ahead (awvalid&&awready) handles
                    // the case where both are acked in the same cycle.
                    if ((aw_done_r || (awvalid && awready)) &&
                        (w_done_r  || (wvalid  && wready))) begin
                        bready <= 1'b1;
                        state  <= WRITE_RESP;
                    end
                end

                WRITE_RESP: begin
                    if (bvalid) begin
                        bready   <= 1'b0;
                        txn_done <= 1'b1;
                        state    <= IDLE;
                    end
                end

                READ_ADDR: begin
                    if (arvalid && arready) begin
                        arvalid <= 1'b0;
                        state   <= READ_DATA;
                    end
                end

                READ_DATA: begin
                    if (rvalid) begin
                        core_read_data <= rdata;
                        rready         <= 1'b0;
                        txn_done       <= 1'b1;
                        state          <= IDLE;
                    end
                end

                default: state <= IDLE;
            endcase
        end
    end

endmodule
