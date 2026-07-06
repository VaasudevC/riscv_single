// Language: SystemVerilog
`timescale 1ns/1ps

/*
 * dtm_glue_cells — hand-written substitutes for PULP-proprietary support
 * cells that dmi_jtag.sv / dmi_jtag_tap.sv instantiate but that are not
 * present in references/: dmi_cdc, tc_clk_inverter, tc_clk_mux2.
 *
 * None of these are debug-protocol decisions — they're generic clock/CDC
 * infrastructure whose required behavior is fully pinned down by how
 * dmi_jtag.sv / dmi_jtag_tap.sv use them, so they're safe to substitute
 * (unlike dm_mem.sv's debug_rom, which is spec-mandated protocol content
 * and was deliberately NOT reconstructed — see architecture doc's "Known
 * Deviations" section).
 */

// ---------------------------------------------------------------------
// cdc_4phase_sync — generic single-outstanding-transfer CDC handshake.
//
// Standard 4-phase (toggle + ack, double-flopped both directions)
// synchronizer: the source domain flips a request-toggle bit each time it
// latches new data; the destination domain double-flops that toggle bit,
// detects the edge, presents the data, and flips its own ack-toggle bit
// back once consumed; the source double-flops the ack-toggle to know it
// may accept the next transfer. This is the standard, well-understood
// pattern PULP's real dmi_cdc.sv (built on their `cdc_2phase` primitive)
// implements — this is a from-scratch equivalent, not a copy, since the
// real cdc_2phase source isn't in references/ either.
// ---------------------------------------------------------------------
// Takes a plain WIDTH parameter (dmi_cdc below instantiates it twice, once
// per direction, with WIDTH set to $bits(dm::dmi_req_t) /
// $bits(dm::dmi_resp_t)) rather than a type parameter, since it's pure
// bit-shuffling infrastructure with no need to know the payload's shape.
module cdc_4phase_sync #(
    parameter int WIDTH = 1
) (
    input  logic             src_clk_i,
    input  logic             src_rst_ni,
    input  logic             src_clear_i,
    input  logic [WIDTH-1:0] src_data_i,
    input  logic             src_valid_i,
    output logic             src_ready_o,

    input  logic             dst_clk_i,
    input  logic             dst_rst_ni,
    output logic [WIDTH-1:0] dst_data_o,
    output logic             dst_valid_o,
    input  logic             dst_ready_i
);

  // ---- source domain: accept + toggle-encode a request ----
  logic req_toggle_q;
  logic [WIDTH-1:0] data_q;
  logic ack_toggle_sync_q;

  assign src_ready_o = (req_toggle_q == ack_toggle_sync_q);

  always_ff @(posedge src_clk_i or negedge src_rst_ni) begin
    if (!src_rst_ni) begin
      req_toggle_q <= 1'b0;
      data_q       <= '0;
    end else if (src_clear_i) begin
      req_toggle_q <= 1'b0;
    end else if (src_valid_i && src_ready_o) begin
      data_q       <= src_data_i;
      req_toggle_q <= ~req_toggle_q;
    end
  end

  // 2-flop synchronizer: req_toggle (src domain) -> dst domain, plus one
  // extra cycle of delay kept around purely to edge-detect the toggle.
  logic req_toggle_sync0_q, req_toggle_sync1_q, req_toggle_sync2_q;
  always_ff @(posedge dst_clk_i or negedge dst_rst_ni) begin
    if (!dst_rst_ni) begin
      req_toggle_sync0_q <= 1'b0;
      req_toggle_sync1_q <= 1'b0;
      req_toggle_sync2_q <= 1'b0;
    end else begin
      req_toggle_sync0_q <= req_toggle_q;
      req_toggle_sync1_q <= req_toggle_sync0_q;
      req_toggle_sync2_q <= req_toggle_sync1_q;
    end
  end

  // ---- destination domain: present + toggle-encode the ack ----
  logic dst_valid_q;
  logic [WIDTH-1:0] dst_data_q;
  logic ack_toggle_q;

  assign dst_valid_o = dst_valid_q;
  assign dst_data_o  = dst_data_q;

  always_ff @(posedge dst_clk_i or negedge dst_rst_ni) begin
    if (!dst_rst_ni) begin
      dst_valid_q  <= 1'b0;
      dst_data_q   <= '0;
      ack_toggle_q <= 1'b0;
    end else begin
      if ((req_toggle_sync1_q != req_toggle_sync2_q) && !dst_valid_q) begin
        dst_data_q  <= data_q;
        dst_valid_q <= 1'b1;
      end
      if (dst_valid_q && dst_ready_i) begin
        dst_valid_q  <= 1'b0;
        ack_toggle_q <= ~ack_toggle_q;
      end
    end
  end

  // 2-flop synchronizer: ack_toggle (dst domain) -> src domain.
  logic ack_toggle_sync0_q;
  always_ff @(posedge src_clk_i or negedge src_rst_ni) begin
    if (!src_rst_ni) begin
      ack_toggle_sync0_q <= 1'b0;
      ack_toggle_sync_q  <= 1'b0;
    end else begin
      ack_toggle_sync0_q <= ack_toggle_q;
      ack_toggle_sync_q  <= ack_toggle_sync0_q;
    end
  end

endmodule : cdc_4phase_sync

// ---------------------------------------------------------------------
// dmi_cdc — the module dmi_jtag.sv actually instantiates. Wraps two
// cdc_4phase_sync channels (req: jtag->core, resp: core->jtag) plus a
// synchronized/stretched reset for core_dmi_rst_no.
// ---------------------------------------------------------------------
module dmi_cdc (
  input  logic          tck_i,
  input  logic          trst_ni,
  input  logic          jtag_dmi_cdc_clear_i,
  input  dm::dmi_req_t  jtag_dmi_req_i,
  output logic          jtag_dmi_ready_o,
  input  logic          jtag_dmi_valid_i,
  output dm::dmi_resp_t jtag_dmi_resp_o,
  output logic          jtag_dmi_valid_o,
  input  logic          jtag_dmi_ready_i,

  input  logic          clk_i,
  input  logic          rst_ni,
  output logic          core_dmi_rst_no,
  output dm::dmi_req_t  core_dmi_req_o,
  output logic          core_dmi_valid_o,
  input  logic          core_dmi_ready_i,
  input  dm::dmi_resp_t core_dmi_resp_i,
  output logic          core_dmi_ready_o,
  input  logic          core_dmi_valid_i
);

  // request channel: jtag (tck) -> core (clk)
  cdc_4phase_sync #(.WIDTH($bits(dm::dmi_req_t))) i_req_cdc (
    .src_clk_i   (tck_i),
    .src_rst_ni  (trst_ni),
    .src_clear_i (jtag_dmi_cdc_clear_i),
    .src_data_i  (jtag_dmi_req_i),
    .src_valid_i (jtag_dmi_valid_i),
    .src_ready_o (jtag_dmi_ready_o),
    .dst_clk_i   (clk_i),
    .dst_rst_ni  (rst_ni),
    .dst_data_o  (core_dmi_req_o),
    .dst_valid_o (core_dmi_valid_o),
    .dst_ready_i (core_dmi_ready_i)
  );

  // response channel: core (clk) -> jtag (tck)
  cdc_4phase_sync #(.WIDTH($bits(dm::dmi_resp_t))) i_resp_cdc (
    .src_clk_i   (clk_i),
    .src_rst_ni  (rst_ni),
    .src_clear_i (1'b0),
    .src_data_i  (core_dmi_resp_i),
    .src_valid_i (core_dmi_valid_i),
    .src_ready_o (core_dmi_ready_o),
    .dst_clk_i   (tck_i),
    .dst_rst_ni  (trst_ni),
    .dst_data_o  (jtag_dmi_resp_o),
    .dst_valid_o (jtag_dmi_valid_o),
    .dst_ready_i (jtag_dmi_ready_i)
  );

  // core_dmi_rst_no: "active-low glitch free reset signal ... asserted for
  // one dmi clock cycle whenever the dmi_jtag is reset (POR or functional
  // reset)." Simplified as a 2FF synchronizer of trst_ni into the clk_i
  // domain, ANDed with the core-side reset — good enough for simulation,
  // not claiming glitch-free silicon behavior.
  logic rst_sync_q1, rst_sync_q2;
  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      rst_sync_q1 <= 1'b0;
      rst_sync_q2 <= 1'b0;
    end else begin
      rst_sync_q1 <= trst_ni;
      rst_sync_q2 <= rst_sync_q1;
    end
  end
  assign core_dmi_rst_no = rst_ni & rst_sync_q2;

endmodule : dmi_cdc

// ---------------------------------------------------------------------
// tc_clk_inverter / tc_clk_mux2 — trivial substitutes for two PULP DFT
// scan-clock primitives referenced by dmi_jtag_tap.sv. Both are dead code
// in this design since testmode_i is tied to 1'b0 throughout jtag_dtm.v;
// real silicon would use vendor-specific clock-mux/inverter cells here for
// scan-test bypass. Plain continuous assigns are behaviorally equivalent
// for simulation.
// ---------------------------------------------------------------------
module tc_clk_inverter (
  input  logic clk_i,
  output logic clk_o
);
  assign clk_o = ~clk_i;
endmodule : tc_clk_inverter

module tc_clk_mux2 (
  input  logic clk0_i,
  input  logic clk1_i,
  input  logic clk_sel_i,
  output logic clk_o
);
  assign clk_o = clk_sel_i ? clk1_i : clk0_i;
endmodule : tc_clk_mux2
