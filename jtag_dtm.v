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

    // Hart-only reset (dmcontrol.ndmreset), previously left unconnected
    // (§6.5) — now wired so OpenOCD's standard `reset halt` sequence can
    // reset just the core (via riscv_axi_system.v's core_reset OR-gate)
    // while jtag_dtm itself stays live on its own separate reset input.
    // This is what makes real halt-on-reset possible: dm_csrs must remain
    // operational while the core is held back, which requires the two to
    // no longer share a single reset signal — see riscv_axi_system.v.
    output wire        ndmreset_o,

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

  // Abstract commands: NOT executed (no debug ROM, per the simplified
  // halt scheme in Sec 6.1) — dm_csrs's command/data/progbuf outputs are
  // otherwise unconnected. cmderror_i is judged per command TYPE rather
  // than blanket-tied to one constant, because the two abstract command
  // types behave very differently once driven by real OpenOCD/GDB rather
  // than the hand-scripted proof test in sim_jtag_dtm.cpp:
  //
  //   AccessRegister (GPR/CSR reads for GDB's register cache): GDB issues
  //   an unconditional `$g` (read all registers) packet the instant it
  //   sees a stop reply — there is no way to make GDB skip this — so these
  //   must keep reporting CmdErrNone (fake success, data 0) or the session
  //   never gets past connecting ("Could not read registers"). The one
  //   exception needing a REAL answer is `misa` (see below). The one
  //   exception needing REJECTION is a 64-bit-wide access: OpenOCD probes
  //   with one specifically to detect XLEN, and a fake "that worked" made
  //   it conclude XLEN=64 on this 32-bit-only core, corrupting the
  //   register-cache sync a different way (truncated 'g' packet).
  //
  //   AccessMemory (actual data writes): OpenOCD's `load` turned out to
  //   prefer this over SBA for writing program data. Since it also
  //   "succeeded" with nothing behind it, a whole ELF load reported no
  //   errors while IMEM silently stayed all-zero (confirmed by dumping
  //   IMEM right after resume). Rejecting this outright is what's needed
  //   to force OpenOCD to fall back to SBA — the one path this design
  //   actually implements and has verified working (sim_jtag_dtm.cpp).
  wire            cmd_valid;
  dm::command_t   cmd;

  wire            cmd_aarsize_unsupported =
      (cmd.cmdtype == dm::AccessRegister) && (cmd.control[22:20] > 3'd2);
  wire            cmd_is_access_memory = (cmd.cmdtype == dm::AccessMemory);
  // postexec=1 (ac_ar_cmd_t bit 18) means "execute the program buffer
  // after this register transfer" — OpenOCD's other fallback for `load`
  // once AccessMemory is rejected: write a target address/data into a
  // register, then trigger a tiny store-loop staged in progbuf_o (also
  // unconnected/no debug ROM). Rejecting this specifically (not full
  // AccessRegister) is what actually forces the fallback all the way
  // down to SBA, while plain postexec=0 register reads for GDB's `$g`
  // keep working.
  wire            cmd_is_postexec =
      (cmd.cmdtype == dm::AccessRegister) && cmd.control[18];

  // A 32-bit-wide `misa` read (CSR 0x301, dm regno = 0x0301) is answered
  // with this core's real, static value (RV32IM: MXL=1<<30 | M<<12 | I<<8)
  // rather than 0. Unlike a GPR/dpc read (real runtime state this design
  // has no honest way to produce without a debug ROM — still not
  // implemented), misa is architecturally constant for this hardware, so
  // this is reporting a fixed hardware fact, not faking execution state.
  // Needed because OpenOCD uses misa to pick which target-description XML
  // to hand GDB; misa=0 produced one gdb-multiarch silently rejected,
  // desyncing its register cache (truncated 'g' packet).
  wire            cmd_is_misa_read =
      (cmd.cmdtype == dm::AccessRegister) && cmd.control[17] && !cmd.control[16]
      && (cmd.control[15:0] == 16'h301) && (cmd.control[22:20] <= 3'd2);
  localparam logic [31:0] Rv32imMisa = 32'h4000_1100; // MXL=1 | M | I

  dmi_jtag #(
    // dmi_jtag.sv's own default (0x00000DB3) is an arbitrary upstream
    // placeholder distinct from dmi_jtag_tap.sv's internal default
    // (0x00000001) that it silently overrides via pass-through. Pinned
    // here to 0x00000001 to match openocd.cfg's `-expected-id` and the
    // architecture doc's TAP description — otherwise OpenOCD's IDCODE
    // scan would mismatch and refuse to recognize the TAP at all.
    .IdcodeValue      (32'h00000001)
  ) i_dmi_jtag (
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
    .ndmreset_o               (ndmreset_o),
    // ndmreset_ack_i normally confirms the hart-reset domain crossing
    // completed (feeds dmstatus.allhavereset); this design has no separate
    // hart-reset domain-crossing logic to report back from (riscv_axi_
    // system.v's core_reset OR-gate takes effect combinationally), so the
    // ack is tied directly to the request itself — an immediate self-ack,
    // simplified the same way cmderror_i/cmdbusy_i are tied off elsewhere.
    .ndmreset_ack_i           (ndmreset_o),
    .dmactive_o               (dmactive),
    .hartsel_o                (hartsel),
    .hartinfo_i               ('0),      // static, unused (no hart-info reporting)
    .halted_i                 (core_halted_i),
    .unavailable_i            (1'b0),
    .resumeack_i              (resumeack),
    .haltreq_o                (haltreq),
    .resumereq_o              (resumereq),
    .clear_resumeack_o        (),
    .cmd_valid_o              (cmd_valid),
    .cmd_o                    (cmd),
    // cmderror_valid_i pulses in lockstep with cmd_valid_o (dm_csrs.sv:
    // cmd_valid_q is itself a one-cycle pulse the cycle after a Command
    // register write), so judging cmd's aarsize combinationally here lands
    // in the same window a real executor's completion report would.
    .cmderror_valid_i         (cmd_valid),
    .cmderror_i               ((cmd_aarsize_unsupported || cmd_is_access_memory
                                  || cmd_is_postexec)
                                 ? dm::CmdErrNotSupported : dm::CmdErrNone),
    .cmdbusy_i                (1'b0),
    .progbuf_o                (),
    .data_o                   (),
    // data0 = misa's real value on a recognized misa read, else 0; data1
    // (upper half, only meaningful for a 64-bit access) stays 0 — 64-bit
    // accesses are already rejected via cmderror_i above.
    .data_i                   ({32'h0, cmd_is_misa_read ? Rv32imMisa : 32'h0}),
    .data_valid_i             (cmd_valid),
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
