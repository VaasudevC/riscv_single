// Language: Verilog 2001
`timescale 1ns/1ps

/*
 * plic — minimal RISC-V-PLIC-spec-compliant interrupt controller,
 * hand-written from scratch against riscv/riscv-plic-spec directly, NOT
 * an adaptation of references/rv_plic.sv. rv_plic.sv is lowRISC's
 * TileLink-UL-native PLIC and depends on four more files (rv_plic_reg_top,
 * rv_plic_reg_pkg, rv_plic_gateway, rv_plic_target) that aren't in
 * references/ either — see riscv_single_phase3_architecture.md's "Known
 * Deviations" section for the full reasoning. rv_plic.sv stays in
 * references/ purely as a register-semantics reference, unused as source.
 *
 * Scope: 1 interrupt source (UART), 1 target (single hart), matching the
 * architecture doc's "1-2 interrupt sources initially" — NMI is explicitly
 * NOT routed through this module (real PLICs don't have an NMI concept;
 * the doc's own gap analysis flags this as a separate hard-wired path to
 * the core's trap logic, which this core doesn't implement yet — see
 * deferred items).
 *
 * Address map — a compacted PLIC register set, NOT the real spec's sparse
 * byte layout (which reserves 4KB just for priority registers and another
 * 4KB for pending bits, assuming up to 1024 sources — impractical for a
 * 1-source PLIC). Offsets below are chosen to preserve the *semantics* of
 * priority/pending/enable/threshold/claim-complete while fitting in a
 * 256 B window, comfortably inside the 4 KB footprint the architecture
 * doc reserves at 0x1000_1000:
 *   0x00  PRIORITY0  [2:0]  R/W  priority of source 1 (0 = never interrupt)
 *   0x04  PENDING    [1]    R    source 1 pending (set by intr_src_i edge/level)
 *   0x08  ENABLE     [1]    R/W  source 1 interrupt-enable for the one target
 *   0x0C  THRESHOLD  [2:0]  R/W  target's priority threshold
 *   0x10  CLAIM      [0:0]  R    reading claims source 1 (returns 1 if claimed,
 *                                 clears pending); writing 1 completes it
 *
 * irq_o: level-sensitive interrupt line to the core, now wired to
 * riscv_core.v's irq_i (see riscv_axi_system.v's plic0 instantiation).
 * isr_vector_addr_o carries the fixed ISR target address alongside it —
 * see that port's own comment below for why it's a hardcoded constant
 * rather than a real per-source vector table.
 */
module plic #(
    parameter DATA_WIDTH = 32,
    parameter ADDR_WIDTH = 8,
    parameter STRB_WIDTH = DATA_WIDTH/8
)
(
    input  wire                   clk,
    input  wire                   rst,

    // AXI4-Lite slave
    input  wire [ADDR_WIDTH-1:0]  s_axil_awaddr,
    input  wire [2:0]             s_axil_awprot,
    input  wire                   s_axil_awvalid,
    output wire                   s_axil_awready,
    input  wire [DATA_WIDTH-1:0]  s_axil_wdata,
    input  wire [STRB_WIDTH-1:0]  s_axil_wstrb,
    input  wire                   s_axil_wvalid,
    output wire                   s_axil_wready,
    output wire [1:0]             s_axil_bresp,
    output wire                   s_axil_bvalid,
    input  wire                   s_axil_bready,
    input  wire [ADDR_WIDTH-1:0]  s_axil_araddr,
    input  wire [2:0]             s_axil_arprot,
    input  wire                   s_axil_arvalid,
    output wire                   s_axil_arready,
    output wire [DATA_WIDTH-1:0]  s_axil_rdata,
    output wire [1:0]             s_axil_rresp,
    output wire                   s_axil_rvalid,
    input  wire                   s_axil_rready,

    // Interrupt source 1 (UART) — level-triggered: asserted while the
    // condition holds, matching uart_axil.v's STATUS bits (OR of
    // rx_frame_err/rx_overrun/rx_busy/tx_busy/rx_valid per the
    // architecture doc's suggestion).
    input  wire                   intr_src_1,

    // Interrupt notification to the (one) target, now wired to
    // riscv_core.v's irq_i (see riscv_axi_system.v's plic0 instantiation).
    output wire                   irq_o,

    // Target vector address, valid whenever irq_o is asserted. Hardcoded
    // rather than derived from a real per-source vector table (this PLIC
    // has exactly one source, so there is nothing to look up) — a real
    // multi-source PLIC would instead read this from a claim/complete-
    // indexed vector table maintained by software, not fix it in RTL.
    output wire [31:0]            isr_vector_addr_o
);
    // 0x0000_0040 is an arbitrary, currently-unused address distinct from
    // both the reset vector (0x0) and NmiVectorAddr (0x8, see
    // riscv_core.v) — chosen with enough headroom that a real ISR could
    // occupy a few instructions there without colliding with the NMI
    // vector.
    localparam [31:0] IsrVectorAddr = 32'h0000_0040;
    assign isr_vector_addr_o = IsrVectorAddr;

    reg [2:0] priority0_reg;
    reg       pending_reg;
    reg       enable_reg;
    reg [2:0] threshold_reg;
    reg       claimed_reg;   // 1 while source 1 is claimed but not yet completed

    // Pending is set on any rising edge OR while the level is asserted and
    // not yet claimed — level-triggered semantics (source deasserting
    // clears pending only if not already claimed, matching a level gateway
    // per riscv-plic-spec section on gateways).
    wire source_active = intr_src_1 && enable_reg;

    // irq_o: asserted when a pending, enabled source's priority exceeds
    // the target's threshold and it hasn't already been claimed.
    assign irq_o = pending_reg && !claimed_reg && (priority0_reg > threshold_reg);

    // ── Write channel — independent AW / W latches (uart_axil.v style) ──
    reg        aw_reg_valid;
    reg [ADDR_WIDTH-1:0] aw_addr_reg;
    reg        w_reg_valid;
    reg [DATA_WIDTH-1:0] w_data_reg;
    reg        bvalid_reg;

    assign s_axil_awready = !aw_reg_valid;
    assign s_axil_wready  = !w_reg_valid;
    assign s_axil_bvalid  = bvalid_reg;
    assign s_axil_bresp   = 2'b00;

    wire wr_en = aw_reg_valid && w_reg_valid && (!bvalid_reg || s_axil_bready);

    // ── Read channel ─────────────────────────────────────────────────────
    reg        arready_reg, rvalid_reg;
    reg [DATA_WIDTH-1:0] rdata_reg;

    assign s_axil_arready = arready_reg;
    assign s_axil_rvalid  = rvalid_reg;
    assign s_axil_rdata   = rdata_reg;
    assign s_axil_rresp   = 2'b00;

    wire rd_en = s_axil_arvalid && !arready_reg && (!rvalid_reg || s_axil_rready);

    always @(posedge clk) begin
        if (rst) begin
            aw_reg_valid  <= 1'b0;
            w_reg_valid   <= 1'b0;
            bvalid_reg    <= 1'b0;
            arready_reg   <= 1'b0;
            rvalid_reg    <= 1'b0;
            rdata_reg     <= {DATA_WIDTH{1'b0}};
            priority0_reg <= 3'd0;
            pending_reg   <= 1'b0;
            enable_reg    <= 1'b0;
            threshold_reg <= 3'd0;
            claimed_reg   <= 1'b0;
        end else begin
            // ── Pending: level-triggered set/clear ──────────────────────
            // Set whenever the (enabled) source is active and not already
            // claimed; a claim (read of CLAIM) clears it below, and it
            // re-asserts on the next cycle if the source is still active
            // after complete (write to CLAIM) — matching a level gateway's
            // behavior in the RISC-V PLIC spec.
            if (source_active && !claimed_reg) pending_reg <= 1'b1;
            else if (!source_active)           pending_reg <= 1'b0;

            // ── Write path ───────────────────────────────────────────────
            if (s_axil_awvalid && s_axil_awready) begin
                aw_addr_reg  <= s_axil_awaddr;
                aw_reg_valid <= 1'b1;
            end
            if (s_axil_wvalid && s_axil_wready) begin
                w_data_reg  <= s_axil_wdata;
                w_reg_valid <= 1'b1;
            end
            if (bvalid_reg && s_axil_bready) bvalid_reg <= 1'b0;

            if (wr_en) begin
                case (aw_addr_reg[7:2])
                    6'h00: priority0_reg <= w_data_reg[2:0];   // 0x00 PRIORITY0
                    6'h02: enable_reg    <= w_data_reg[0];     // 0x08 ENABLE
                    6'h03: threshold_reg <= w_data_reg[2:0];   // 0x0C THRESHOLD
                    6'h04: if (w_data_reg[0]) claimed_reg <= 1'b0; // 0x10 CLAIM/COMPLETE
                    default: ;
                endcase
                aw_reg_valid <= 1'b0;
                w_reg_valid  <= 1'b0;
                bvalid_reg   <= 1'b1;
            end

            // ── Read path ────────────────────────────────────────────────
            if (rvalid_reg && s_axil_rready) rvalid_reg <= 1'b0;

            arready_reg <= 1'b0;
            if (rd_en) begin
                arready_reg <= 1'b1;
                rvalid_reg  <= 1'b1;
                case (s_axil_araddr[7:2])
                    6'h00: rdata_reg <= {29'b0, priority0_reg};
                    6'h01: rdata_reg <= {31'b0, pending_reg};
                    6'h02: rdata_reg <= {31'b0, enable_reg};
                    6'h03: rdata_reg <= {29'b0, threshold_reg};
                    6'h04: begin  // CLAIM: reading claims the source
                        rdata_reg <= {31'b0, (pending_reg && !claimed_reg)};
                        if (pending_reg && !claimed_reg) begin
                            claimed_reg <= 1'b1;
                            pending_reg <= 1'b0;
                        end
                    end
                    default: rdata_reg <= {DATA_WIDTH{1'b0}};
                endcase
            end
        end
    end

endmodule
