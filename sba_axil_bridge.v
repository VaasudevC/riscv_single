// Language: Verilog 2001
`timescale 1ns/1ps

/*
 * sba_axil_bridge — translates the Debug Module's System Bus Access (SBA)
 * unit's simple request/grant bus-master interface (dm_sba.sv's
 * master_req_o/master_add_o/master_we_o/master_wdata_o/master_be_o and
 * master_gnt_i/master_r_valid_i/master_r_err_i/master_r_rdata_i, an
 * OBI-like req/gnt + single completion-pulse protocol) into an AXI4-Lite
 * master port, so the DM's debug-only memory access becomes the second
 * master on the Tier-1 crossbar (jtag_dtm_stub.v's old slot).
 *
 * Mirrors axi_master_bridge.v's FSM structure and naming conventions
 * exactly (IDLE -> WRITE_ADDR -> WRITE_RESP / IDLE -> READ_ADDR ->
 * READ_DATA, independent aw_done_r/w_done_r tracking) so the two AXI
 * master bridges in this SoC read the same way. Differences from
 * axi_master_bridge.v:
 *   - Adds a req/gnt handshake (sba_gnt_o) on the SBA side, since dm_sba.sv
 *     expects an explicit grant before it stops asserting master_req_o —
 *     axi_master_bridge.v's core-side interface has no equivalent (the
 *     core just holds mem_read/mem_write until core_stall deasserts).
 *   - sba_r_valid_o fires as a single completion pulse for BOTH reads and
 *     writes (dm_sba.sv's sbdata_valid_o gates both its WaitRead and
 *     WaitWrite states — this OBI-style interface treats "read data valid"
 *     as a generic "transaction complete" signal, unlike axi_master_bridge
 *     which only produces core_read_data on reads).
 *   - Exposes sba_busy_o, asserted for the full in-flight window (state !=
 *     IDLE). This becomes SBA_Master_Halt in riscv_axi_system.v's halt
 *     OR-gate (architecture doc section 2) — it is NOT the same signal as
 *     dm_sba.sv's internal sbbusy_o, which isn't reachable from outside
 *     dm_top.sv/dm_sba.sv without either exposing a new port on those
 *     read-only reference files or bypassing dm_top.sv's fixed internal
 *     wiring; this bridge's own transaction-in-flight window is functionally
 *     equivalent (asserted for the same wall-clock span: request through
 *     response) and is a signal jtag_dtm.v already owns.
 */
module sba_axil_bridge (
    input  wire        clk,
    input  wire        reset,

    // SBA side (dm_sba.sv's master_* ports — inputs here are dm_sba's
    // outputs, outputs here are dm_sba's inputs)
    input  wire        sba_req_i,
    input  wire [31:0] sba_addr_i,
    input  wire        sba_we_i,
    input  wire [31:0] sba_wdata_i,
    input  wire [3:0]  sba_be_i,
    output reg         sba_gnt_o,
    output reg         sba_r_valid_o,
    output reg         sba_r_err_o,
    output wire        sba_r_other_err_o,
    output reg  [31:0] sba_r_rdata_o,

    // SBA_Master_Halt: asserted for the full in-flight transaction window
    output wire        sba_busy_o,

    // AXI4-Lite master — Write Address Channel
    output reg  [31:0] m_axil_awaddr,
    output wire [2:0]  m_axil_awprot,
    output reg         m_axil_awvalid,
    input  wire        m_axil_awready,

    // Write Data Channel
    output reg  [31:0] m_axil_wdata,
    output reg  [3:0]  m_axil_wstrb,
    output reg         m_axil_wvalid,
    input  wire        m_axil_wready,

    // Write Response Channel
    input  wire [1:0]  m_axil_bresp,
    input  wire        m_axil_bvalid,
    output reg         m_axil_bready,

    // Read Address Channel
    output reg  [31:0] m_axil_araddr,
    output wire [2:0]  m_axil_arprot,
    output reg         m_axil_arvalid,
    input  wire        m_axil_arready,

    // Read Data Channel
    input  wire [31:0] m_axil_rdata,
    input  wire [1:0]  m_axil_rresp,
    input  wire        m_axil_rvalid,
    output reg         m_axil_rready
);

    // No "other" bus error concept in this simple system.
    assign sba_r_other_err_o = 1'b0;
    assign m_axil_awprot = 3'b0;
    assign m_axil_arprot = 3'b0;

    localparam IDLE       = 3'd0;
    localparam WRITE_ADDR = 3'd1;
    localparam WRITE_RESP = 3'd2;
    localparam READ_ADDR  = 3'd3;
    localparam READ_DATA  = 3'd4;

    reg [2:0] state;
    reg       aw_done_r, w_done_r;

    assign sba_busy_o = (state != IDLE);

    // Combinational grant: accept a new SBA request the same cycle it
    // appears, as long as we're idle (single-outstanding-transaction bridge,
    // matches dm_sba.sv's expectation that gnt can assert while req is
    // still held high in its Read/Write states).
    always @* sba_gnt_o = (state == IDLE) && sba_req_i;

    always @(posedge clk or posedge reset) begin
        if (reset) begin
            state          <= IDLE;
            aw_done_r      <= 1'b0;
            w_done_r       <= 1'b0;
            m_axil_awaddr  <= 32'b0;
            m_axil_awvalid <= 1'b0;
            m_axil_wdata   <= 32'b0;
            m_axil_wstrb   <= 4'b0;
            m_axil_wvalid  <= 1'b0;
            m_axil_bready  <= 1'b0;
            m_axil_araddr  <= 32'b0;
            m_axil_arvalid <= 1'b0;
            m_axil_rready  <= 1'b0;
            sba_r_valid_o  <= 1'b0;
            sba_r_err_o    <= 1'b0;
            sba_r_rdata_o  <= 32'b0;
        end else begin
            // sba_r_valid_o auto-clears every cycle; overridden below when
            // a transaction actually completes.
            sba_r_valid_o <= 1'b0;

            case (state)
                IDLE: begin
                    aw_done_r <= 1'b0;
                    w_done_r  <= 1'b0;
                    if (sba_req_i && sba_we_i) begin
                        m_axil_awaddr  <= sba_addr_i;
                        m_axil_awvalid <= 1'b1;
                        m_axil_wdata   <= sba_wdata_i;
                        m_axil_wstrb   <= sba_be_i;
                        m_axil_wvalid  <= 1'b1;
                        state          <= WRITE_ADDR;
                    end else if (sba_req_i && !sba_we_i) begin
                        m_axil_araddr  <= sba_addr_i;
                        m_axil_arvalid <= 1'b1;
                        m_axil_rready  <= 1'b1;
                        state          <= READ_ADDR;
                    end
                end

                WRITE_ADDR: begin
                    // Independent AW/W handshake tracking, same reasoning
                    // as axi_master_bridge.v: the crossbar pipeline may
                    // accept them in different cycles.
                    if (m_axil_awvalid && m_axil_awready) begin
                        m_axil_awvalid <= 1'b0;
                        aw_done_r      <= 1'b1;
                    end
                    if (m_axil_wvalid && m_axil_wready) begin
                        m_axil_wvalid <= 1'b0;
                        w_done_r      <= 1'b1;
                    end
                    if ((aw_done_r || (m_axil_awvalid && m_axil_awready)) &&
                        (w_done_r  || (m_axil_wvalid  && m_axil_wready))) begin
                        m_axil_bready <= 1'b1;
                        state         <= WRITE_RESP;
                    end
                end

                WRITE_RESP: begin
                    if (m_axil_bvalid) begin
                        m_axil_bready <= 1'b0;
                        sba_r_valid_o <= 1'b1;
                        sba_r_err_o   <= (m_axil_bresp != 2'b00);
                        state         <= IDLE;
                    end
                end

                READ_ADDR: begin
                    // Matches axi_master_bridge.v's READ_ADDR exactly: only
                    // the AR handshake happens here; R-channel completion
                    // is handled in READ_DATA below.
                    if (m_axil_arvalid && m_axil_arready) begin
                        m_axil_arvalid <= 1'b0;
                        state          <= READ_DATA;
                    end
                end

                READ_DATA: begin
                    if (m_axil_rvalid) begin
                        sba_r_rdata_o <= m_axil_rdata;
                        sba_r_err_o   <= (m_axil_rresp != 2'b00);
                        m_axil_rready <= 1'b0;
                        sba_r_valid_o <= 1'b1;
                        state         <= IDLE;
                    end
                end

                default: state <= IDLE;
            endcase
        end
    end

endmodule
