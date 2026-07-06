// Language: SystemVerilog
`timescale 1ns/1ps

/*
 * jtag_dtm — real RISC-V JTAG Debug Transport Module, replacing
 * jtag_dtm_stub.v as the second master on the Tier-1 memory crossbar
 * (s02, matching jtag_dtm_stub.v's exact port shape — see
 * riscv_axi_system.v's old jtag instantiation before this change).
 *
 * Adapted from pulp-platform/riscv-dbg:
 *   dmi_jtag_tap.sv, dmi_jtag.sv, dm_pkg.sv, dm_csrs.sv, dm_sba.sv
 *   (repo-root copies, byte-identical to references/ — Icarus Verilog 11.0
 *   could not elaborate these at all, even in -g2012 mode: it crashes on
 *   ANY use of a package-scoped packed-struct/enum type in a module —
 *   ports, casts, even plain internal variable declarations, confirmed via
 *   minimal repros unrelated to this project. Verilator 4.038 handles all
 *   of this natively, so this integration's simulation flow uses Verilator
 *   instead of the existing Icarus+vvp Makefile targets; see
 *   riscv_single_phase3_architecture.md's "Known Deviations" section.)
 *
 * fifo_v3.sv / dtm_glue_cells.sv (dmi_cdc, tc_clk_inverter, tc_clk_mux2) are
 * genuinely missing dependencies regardless of simulator (PULP common_cells
 * modules, not in references/) — hand-written from scratch, documented in
 * their own file headers.
 *
 * Deliberately NOT used: dm_top.sv, dm_mem.sv, debug_rom.sv /
 * debug_rom_one_scratch.sv. dm_top.sv's fixed internal wiring routes
 * dm_mem's halted_o (driven only by the CPU trapping into a debug ROM at
 * a fixed address and writing back a status word — full RISC-V
 * "execution-based debug", requiring dcsr/dpc CSRs and a debug-mode PC
 * redirect this core doesn't have) into dm_csrs's halted_i, and that
 * signal isn't reachable from outside dm_top.sv without either exposing a
 * new port on those read-only reference files or editing them (both
 * against this project's rules). Per the agreed simplified halt scheme,
 * this module instantiates dm_csrs + dm_sba directly and feeds dm_csrs's
 * halted_i straight from riscv_core.v's own core_halted output instead —
 * see the "Known Deviations from Spec" section of
 * riscv_single_phase3_architecture.md for the full reasoning and its
 * consequence (OpenOCD's real `riscv halt` handshake is not spec-complete
 * here; the wire-level halt_req/core_halted handshake is real and correct,
 * dmstatus.anyhalted now DOES reflect true core state — better than a
 * dm_top.sv-based wiring would have allowed, since that path can never be
 * driven at all without a debug-ROM-capable core).
 *
 * IR length: 5 bits, matching dmi_jtag.sv's hardcoded
 * `dmi_jtag_tap #(.IrLength(5))` instantiation and the architecture doc's
 * `-irlen 5` OpenOCD target.
 */
module jtag_dtm (
    input  wire        clk,
    input  wire        reset,

    // 5-wire JTAG (off-chip, to OpenOCD/probe)
    input  wire        tck_i,
    input  wire        tms_i,
    input  wire        trst_ni,
    input  wire        td_i,
    output wire        td_o,
    output wire        tdo_oe_o,

    // Two-way halt handshake with riscv_core.v (architecture doc section 2)
    output wire        debug_halt_o,      // Debug_Halt: halt requested via DMI
    output wire        sba_master_halt_o, // SBA_Master_Halt: SBA transaction in flight
    input  wire        core_halted_i,     // looped back from riscv_core.v

    // AXI4-Lite master — same port names/shape as jtag_dtm_stub.v
    output wire [31:0] m_axil_awaddr,
    output wire [2:0]  m_axil_awprot,
    output wire        m_axil_awvalid,
    input  wire        m_axil_awready,

    output wire [31:0] m_axil_wdata,
    output wire [3:0]  m_axil_wstrb,
    output wire        m_axil_wvalid,
    input  wire        m_axil_wready,

    input  wire [1:0]  m_axil_bresp,
    input  wire        m_axil_bvalid,
    output wire        m_axil_bready,

    output wire [31:0] m_axil_araddr,
    output wire [2:0]  m_axil_arprot,
    output wire        m_axil_arvalid,
    input  wire        m_axil_arready,

    input  wire [31:0] m_axil_rdata,
    input  wire [1:0]  m_axil_rresp,
    input  wire        m_axil_rvalid,
    output wire        m_axil_rready
);

  // dm_csrs/dm_sba/dmi_jtag all use active-low reset; this repo's
  // convention is active-high `reset`.
  wire rst_ni = ~reset;

  // ------------------------------------------------------------------
  // DMI channel: dmi_jtag (TAP + CDC) <-> dm_csrs
  // ------------------------------------------------------------------
  wire            dmi_rst_ni;
  dm::dmi_req_t   dmi_req;
  wire            dmi_req_valid;
  wire            dmi_req_ready;
  dm::dmi_resp_t  dmi_resp;
  wire            dmi_resp_valid;
  wire            dmi_resp_ready;

  dmi_jtag i_dmi_jtag (
    .clk_i            (clk),
    .rst_ni           (rst_ni),
    .testmode_i       (1'b0),

    .dmi_rst_no       (dmi_rst_ni),
    .dmi_req_o        (dmi_req),
    .dmi_req_valid_o  (dmi_req_valid),
    .dmi_req_ready_i  (dmi_req_ready),

    .dmi_resp_i       (dmi_resp),
    .dmi_resp_ready_o  (dmi_resp_ready),
    .dmi_resp_valid_i  (dmi_resp_valid),

    .tck_i            (tck_i),
    .tms_i            (tms_i),
    .trst_ni          (trst_ni),
    .td_i             (td_i),
    .td_o             (td_o),
    .tdo_oe_o         (tdo_oe_o)
  );

  // ------------------------------------------------------------------
  // dm_csrs — DMI register shell (dmcontrol/dmstatus/abstractcs/sbcs/...)
  // ------------------------------------------------------------------
  wire        dmactive;
  wire [19:0] hartsel;
  wire        haltreq;      // = Debug_Halt (single hart, hartsel always 0)
  wire        resumereq;

  // System Bus Access (SBA) — wired exactly as dm_top.sv wires dm_csrs<->dm_sba
  wire [31:0] sbaddress_csrs_sba;
  wire [31:0] sbaddress_sba_csrs;
  wire        sbaddress_write_valid;
  wire        sbreadonaddr;
  wire        sbautoincrement;
  wire [2:0]  sbaccess;
  wire        sbreadondata;
  wire [31:0] sbdata_write;
  wire        sbdata_read_valid;
  wire        sbdata_write_valid;
  wire [31:0] sbdata_read;
  wire        sbdata_valid;
  wire        sbbusy;
  wire        sberror_valid;
  wire [2:0]  sberror;

  // resumeack_i: "the hart acknowledges having resumed whenever it isn't
  // currently halted" — a direct function of core_halted_i, since this
  // simplified scheme has no separate resume-tracking state machine (no
  // debug-ROM execution model to track "resuming" as its own phase).
  wire resumeack = ~core_halted_i;

  dm_csrs #(
    .NrHarts   (1),
    .BusWidth  (32)
    // SelectableHarts defaults to {1{1'b1}} = 1'b1
  ) i_dm_csrs (
    .clk_i                    (clk),
    .rst_ni                   (rst_ni),
    .next_dm_addr_i           (32'h0),   // single DM, no chaining
    .testmode_i               (1'b0),
    .dmi_rst_ni               (dmi_rst_ni),
    .dmi_req_valid_i          (dmi_req_valid),
    .dmi_req_ready_o          (dmi_req_ready),
    .dmi_req_i                (dmi_req),
    .dmi_resp_valid_o         (dmi_resp_valid),
    .dmi_resp_ready_i         (dmi_resp_ready),
    .dmi_resp_o               (dmi_resp),
    .ndmreset_o               (),        // not wired this pass — see
                                         // architecture doc §6.5
    .ndmreset_ack_i           (1'b0),
    .dmactive_o               (dmactive),
    .hartsel_o                (hartsel),
    .hartinfo_i               ('0),      // static, unused (no hart-info reporting)
    .halted_i                 (core_halted_i),
    .unavailable_i            (1'b0),
    .resumeack_i              (resumeack),
    .haltreq_o                (haltreq),
    .resumereq_o              (resumereq),
    .clear_resumeack_o        (),
    .cmd_valid_o              (),
    .cmd_o                    (),
    .cmderror_valid_i         (1'b0),
    .cmderror_i               (dm::CmdErrNone),
    .cmdbusy_i                (1'b0),
    .progbuf_o                (),
    .data_o                   (),
    .data_i                   ({dm::DataCount{32'h0}}),
    .data_valid_i             (1'b0),
    .sbaddress_o              (sbaddress_csrs_sba),
    .sbaddress_i              (sbaddress_sba_csrs),
    .sbaddress_write_valid_o  (sbaddress_write_valid),
    .sbreadonaddr_o           (sbreadonaddr),
    .sbautoincrement_o        (sbautoincrement),
    .sbaccess_o               (sbaccess),
    .sbreadondata_o           (sbreadondata),
    .sbdata_o                 (sbdata_write),
    .sbdata_read_valid_o      (sbdata_read_valid),
    .sbdata_write_valid_o     (sbdata_write_valid),
    .sbdata_i                 (sbdata_read),
    .sbdata_valid_i           (sbdata_valid),
    .sbbusy_i                 (sbbusy),
    .sberror_valid_i          (sberror_valid),
    .sberror_i                (sberror)
  );

  assign debug_halt_o = haltreq;

  // ------------------------------------------------------------------
  // dm_sba — System Bus Access master FSM
  // ------------------------------------------------------------------
  wire        sba_master_req;
  wire [31:0] sba_master_addr;
  wire        sba_master_we;
  wire [31:0] sba_master_wdata;
  wire [3:0]  sba_master_be;
  wire        sba_master_gnt;
  wire        sba_master_r_valid;
  wire        sba_master_r_err;
  wire        sba_master_r_other_err;
  wire [31:0] sba_master_r_rdata;

  dm_sba #(
    .BusWidth       (32),
    .ReadByteEnable (1)
  ) i_dm_sba (
    .clk_i                    (clk),
    .rst_ni                   (rst_ni),
    .dmactive_i               (dmactive),

    .master_req_o             (sba_master_req),
    .master_add_o             (sba_master_addr),
    .master_we_o              (sba_master_we),
    .master_wdata_o           (sba_master_wdata),
    .master_be_o              (sba_master_be),
    .master_gnt_i             (sba_master_gnt),
    .master_r_valid_i         (sba_master_r_valid),
    .master_r_err_i           (sba_master_r_err),
    .master_r_other_err_i     (sba_master_r_other_err),
    .master_r_rdata_i         (sba_master_r_rdata),

    .sbaddress_i              (sbaddress_csrs_sba),
    .sbaddress_o              (sbaddress_sba_csrs),
    .sbaddress_write_valid_i  (sbaddress_write_valid),
    .sbreadonaddr_i           (sbreadonaddr),
    .sbautoincrement_i        (sbautoincrement),
    .sbaccess_i               (sbaccess),
    .sbreadondata_i           (sbreadondata),
    .sbdata_i                 (sbdata_write),
    .sbdata_read_valid_i      (sbdata_read_valid),
    .sbdata_write_valid_i     (sbdata_write_valid),
    .sbdata_o                 (sbdata_read),
    .sbdata_valid_o           (sbdata_valid),
    .sbbusy_o                 (sbbusy),
    .sberror_valid_o          (sberror_valid),
    .sberror_o                (sberror)
  );

  // ------------------------------------------------------------------
  // sba_axil_bridge — dm_sba's req/gnt bus master -> AXI4-Lite master
  // ------------------------------------------------------------------
  sba_axil_bridge i_sba_axil_bridge (
    .clk                (clk),
    .reset              (reset),

    .sba_req_i          (sba_master_req),
    .sba_addr_i         (sba_master_addr),
    .sba_we_i           (sba_master_we),
    .sba_wdata_i        (sba_master_wdata),
    .sba_be_i           (sba_master_be),
    .sba_gnt_o          (sba_master_gnt),
    .sba_r_valid_o      (sba_master_r_valid),
    .sba_r_err_o        (sba_master_r_err),
    .sba_r_other_err_o  (sba_master_r_other_err),
    .sba_r_rdata_o      (sba_master_r_rdata),

    .sba_busy_o         (sba_master_halt_o),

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

endmodule
