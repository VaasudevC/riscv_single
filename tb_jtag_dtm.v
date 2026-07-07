// Language: SystemVerilog
`timescale 1ns/1ps

/*
 * tb_jtag_dtm — minimal fake AXI4-Lite slave wrapped around jtag_dtm.v, for
 * the Verilator-driven proof-of-integration test (sim_jtag_dtm.cpp). Not
 * an iverilog testbench (jtag_dtm.v needs Verilator — see architecture
 * doc's "Known Deviations"), and not exercising the real crossbar/IMEM/
 * DMEM (that's covered by sim_axi_regress.cpp) — this isolates jtag_dtm.v
 * itself against a trivial always-ready responder, so a single-word SBA
 * write completing here proves the SBA-to-AXI4-Lite bridge's handshake is
 * correct independent of the rest of the SoC.
 */
module tb_jtag_dtm (
    input  wire        clk,
    input  wire        reset,

    input  wire        tck_i,
    input  wire        tms_i,
    input  wire        trst_ni,
    input  wire        td_i,
    output wire        td_o,
    output wire        tdo_oe_o,

    output wire        debug_halt_o,
    output wire        sba_master_halt_o,
    input  wire        core_halted_i,

    // Visible to the C++ harness for pass/fail checking.
    output wire [31:0] fake_mem_last_awaddr,
    output wire [31:0] fake_mem_last_wdata
);

  wire [31:0] m_axil_awaddr;
  wire [2:0]  m_axil_awprot;
  wire        m_axil_awvalid;
  wire        m_axil_awready;
  wire [31:0] m_axil_wdata;
  wire [3:0]  m_axil_wstrb;
  wire        m_axil_wvalid;
  wire        m_axil_wready;
  wire [1:0]  m_axil_bresp;
  wire        m_axil_bvalid;
  wire        m_axil_bready;
  wire [31:0] m_axil_araddr;
  wire [2:0]  m_axil_arprot;
  wire        m_axil_arvalid;
  wire        m_axil_arready;
  wire [31:0] m_axil_rdata;
  wire [1:0]  m_axil_rresp;
  wire        m_axil_rvalid;
  wire        m_axil_rready;

  jtag_dtm dut (
    .clk                (clk),
    .reset              (reset),
    .tck_i              (tck_i),
    .tms_i              (tms_i),
    .trst_ni            (trst_ni),
    .td_i               (td_i),
    .td_o               (td_o),
    .tdo_oe_o           (tdo_oe_o),
    .debug_halt_o       (debug_halt_o),
    .sba_master_halt_o  (sba_master_halt_o),
    .core_halted_i      (core_halted_i),
    .ndmreset_o         (),   // not exercised by this proof test
    .m_axil_awaddr      (m_axil_awaddr),
    .m_axil_awprot      (m_axil_awprot),
    .m_axil_awvalid     (m_axil_awvalid),
    .m_axil_awready     (m_axil_awready),
    .m_axil_wdata       (m_axil_wdata),
    .m_axil_wstrb       (m_axil_wstrb),
    .m_axil_wvalid      (m_axil_wvalid),
    .m_axil_wready      (m_axil_wready),
    .m_axil_bresp       (m_axil_bresp),
    .m_axil_bvalid      (m_axil_bvalid),
    .m_axil_bready      (m_axil_bready),
    .m_axil_araddr      (m_axil_araddr),
    .m_axil_arprot      (m_axil_arprot),
    .m_axil_arvalid     (m_axil_arvalid),
    .m_axil_arready     (m_axil_arready),
    .m_axil_rdata       (m_axil_rdata),
    .m_axil_rresp       (m_axil_rresp),
    .m_axil_rvalid      (m_axil_rvalid),
    .m_axil_rready      (m_axil_rready)
  );

  // ---- trivial always-ready fake AXI4-Lite slave ----
  reg [31:0] last_awaddr_q, last_wdata_q;
  assign fake_mem_last_awaddr = last_awaddr_q;
  assign fake_mem_last_wdata  = last_wdata_q;

  assign m_axil_awready = 1'b1;
  assign m_axil_wready  = 1'b1;
  assign m_axil_arready = 1'b1;
  assign m_axil_bresp   = 2'b00;
  assign m_axil_rresp   = 2'b00;
  assign m_axil_rdata   = 32'hCAFE_0000 | m_axil_araddr[15:0];

  reg bvalid_q, rvalid_q;
  assign m_axil_bvalid = bvalid_q;
  assign m_axil_rvalid = rvalid_q;

  always @(posedge clk or posedge reset) begin
    if (reset) begin
      bvalid_q      <= 1'b0;
      rvalid_q      <= 1'b0;
      last_awaddr_q <= 32'b0;
      last_wdata_q  <= 32'b0;
    end else begin
      if (m_axil_awvalid && m_axil_awready) last_awaddr_q <= m_axil_awaddr;
      if (m_axil_wvalid  && m_axil_wready)  last_wdata_q  <= m_axil_wdata;

      if (m_axil_awvalid && m_axil_wvalid && !bvalid_q) bvalid_q <= 1'b1;
      else if (m_axil_bready) bvalid_q <= 1'b0;

      if (m_axil_arvalid && !rvalid_q) rvalid_q <= 1'b1;
      else if (m_axil_rready) rvalid_q <= 1'b0;
    end
  end

endmodule
