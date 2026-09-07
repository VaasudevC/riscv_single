// Language: Verilog 2001
`timescale 1ns/1ps

/*
 * riscv_axi_system — two-tier AXI4-Lite SoC with real JTAG debug.
 *
 * Block diagram:
 *
 *   ┌──────────────┐        ┌──────────────────────────┐
 *   │  riscv_core  │        │  axil_crossbar_wrap_3x4  │  (Tier 1 — memory)
 *   │              │ IF AXI │                          │ m00 │ IMEM axil_ram
 *   │  if_addr ────┼──────► │ s00 (IF bridge)          ├────►│ 0x0000_0000 64KB
 *   │  if_instr ◄──┼────────┤                          │
 *   │              │        │                          │ m01 │ DMEM axil_ram
 *   │  mem_*  ─────┼──────► │ s01 (MEM bridge)         ├────►│ 0x0001_0000 64KB
 *   │              │        │                          │
 *   │ halt_req◄────┼───┐    │ s02 (jtag_dtm SBA bridge)│ m02 │ peripheral-bridge
 *   │ core_halted──┼─┐ │    │      (real DTM master)   ├────►│ window (pass-through,
 *   └──────────────┘ │ │    │                          │ m03 │ mac_accel (Phase 4)
 *                     │ │    │                          ├────►│ 0x2000_0000 64KB
 *                     │ │    └──────────────────────────┘      no separate module —
 *                     │ │                                     same AXI4-Lite on
 *                     │ │    ┌──────────────────────────┐     both sides)
 *                     │ └────┤  jtag_dtm                │           │
 *                     │      │  (dmi_jtag+dm_csrs+dm_sba │           ▼
 *                     └──────┤   +sba_axil_bridge)       │  ┌──────────────────────┐
 *                            │  TCK/TMS/TDI/TDO/TRST     │  │ axil_crossbar_wrap_1x2│ (Tier 2 — peripheral)
 *                            └──────────────────────────┘  │ s00                    │
 *                                                           │            m00 │ uart_axil
 *                                                           │           ├────►│ 0x1000_0000 256B
 *                                                           │            m01 │ plic
 *                                                           │           └────►│ 0x1000_1000 4KB
 *                                                           └────────────────┘
 *
 * Address map:
 *   0x0000_0000 – 0x0000_FFFF   64 KB  IMEM  (instruction fetch)      — Tier 1
 *   0x0001_0000 – 0x0001_FFFF   64 KB  DMEM  (data load/store)        — Tier 1
 *   0x1000_0000 – 0x1000_00FF  256 B   UART  (AXI4-Lite UART)         — Tier 2
 *   0x1000_1000 – 0x1000_1FFF  4 KB    PLIC  (interrupt controller)   — Tier 2
 *   0x2000_0000 – 0x2000_FFFF   64 KB  MAC   (mac_accel, Phase 4)      — Tier 1
 *
 * Stall vs. halt — kept on separate wires throughout, never merged
 * upstream of riscv_core.v (architecture doc section 2's explicit
 * constraint):
 *   core_stall = if_stall | mem_stall           — bus-busy, from the crossbar side
 *   halt_req   = Debug_Halt | SBA_Master_Halt   — debug-only, from the DTM/SBA side
 * Both freeze the PC (the OR of the two is formed only inside
 * riscv_core.v's own pc-update always block), but neither the crossbar nor
 * any bridge ever sees or generates the other's signal.
 *
 * jtag_dtm_stub.v is no longer instantiated here but is kept, untouched,
 * elsewhere in the repo — see riscv_single_phase3_architecture.md's
 * "Known Deviations" section for the rollback path (this is the one
 * instantiation block to revert to fall back to the passive stub).
 */
/*
 * Phase 4 addendum: Tier 1 is now axil_crossbar_wrap_3x4 — the fourth
 * master port m03 (0x2000_0000, 64 KB) goes straight to mac_accel.v, the
 * AXI4-Lite MAC accelerator.  It sits on Tier 1 rather than the Tier-2
 * peripheral bus because its weight SRAM alone is 32 KB, four times the
 * whole 8 KB Tier-2 window; and because being a Tier-1 slave means the
 * JTAG SBA master (s02) can load it directly for free.  Same sys_reset
 * domain as the other bus-facing blocks; its SRAM contents survive an
 * ndmreset like IMEM/DMEM do (only its FSM/FIFO/status are reset).
 */
module riscv_axi_system (
    input  wire clk,
    input  wire reset,

    // Separate, DM-only reset (power-on only — see sys_reset below for
    // why this can't be the same wire as `reset`). Real halt-on-reset
    // requires the debug module to stay operational while the hart is
    // held back; sharing one reset makes that structurally impossible
    // (the DM can't latch a haltreq from a hart it's also held in reset
    // with). Existing testbenches that don't exercise the DTM just tie
    // this to `reset` — see tb_riscv_axi_system.v/tb_uart_axi.v.
    input  wire dm_reset,

    output wire uart_txd,
    input  wire uart_rxd,

    // 5-wire JTAG (off-chip, to OpenOCD/probe) — jtag_dtm_stub.v exposed
    // none of these (it was a passive AXI-only placeholder); the real DTM
    // needs the actual TAP pins threaded up to the chip boundary.
    input  wire tck_i,
    input  wire tms_i,
    input  wire trst_ni,
    input  wire td_i,
    output wire td_o,
    output wire tdo_oe_o
);

    // ──────────────────────────────────────────────────────────────────────
    // Stall wires (bus-busy only — see header comment on the stall/halt split)
    // ──────────────────────────────────────────────────────────────────────
    wire if_stall, mem_stall;
    wire core_stall = if_stall | mem_stall;

    // ──────────────────────────────────────────────────────────────────────
    // System reset (dmcontrol.ndmreset via jtag_dtm's ndmreset_o, ORed with
    // the full-chip `reset`). Routed to the cpu, both crossbars, and the
    // peripherals (UART, PLIC) — everything except IMEM/DMEM (axil_ram),
    // which stay on plain `reset` only. That split is deliberate, not an
    // oversight: OpenOCD's `reset halt` is meant to give a clean restart of
    // the hart and its bus-facing control logic (matching real hardware,
    // where a warm/soft reset typically clears peripheral state machines
    // too) without erasing whatever program image was already loaded into
    // memory over SBA — wiring ndmreset into the RAMs as well would defeat
    // the entire point of a hart-only reset the moment a debugger issues a
    // second `reset halt` mid-session.
    // ──────────────────────────────────────────────────────────────────────
    wire ndmreset;
    wire sys_reset = reset | ndmreset;

    // ──────────────────────────────────────────────────────────────────────
    // Debug halt wires (architecture doc section 2)
    // ──────────────────────────────────────────────────────────────────────
    // `verilator public` so sim_openocd_bridge.cpp can log it directly for
    // diagnostics (the actual halt-before-boot sequencing is now done via
    // OpenOCD's own `reset halt` / dmcontrol.ndmreset — see sys_reset
    // below — not by the harness watching this wire); without this
    // annotation Verilator may fold the wire into an expression instead of
    // keeping it as a readable symbol.
    wire debug_halt        /* verilator public */; // from jtag_dtm: DMI haltreq
    wire sba_master_halt;   // from jtag_dtm: SBA transaction in flight
    wire halt_req /* verilator public */;
    assign halt_req = debug_halt | sba_master_halt;
    wire core_halted /* verilator public */;  // looped back from riscv_core.v into jtag_dtm

    // ──────────────────────────────────────────────────────────────────────
    // MEM-request gating
    //
    // While the IF bridge is still fetching (if_stall=1), if_instr holds
    // the previous instruction.  The control unit decodes that stale
    // instruction and may assert mem_read/mem_write.  Gate those signals
    // here so the MEM bridge only starts a transaction when the
    // instruction word is architecturally valid (if_stall=0).
    // ──────────────────────────────────────────────────────────────────────
    wire mem_read_valid  = mem_read  & !if_stall;
    wire mem_write_valid = mem_write & !if_stall;

    // ──────────────────────────────────────────────────────────────────────
    // CPU ↔ IF bridge
    // ──────────────────────────────────────────────────────────────────────
    wire [31:0] if_addr, if_instr;

    // ──────────────────────────────────────────────────────────────────────
    // CPU ↔ MEM bridge
    // ──────────────────────────────────────────────────────────────────────
    wire        mem_read, mem_write;
    wire [2:0]  mem_funct3;
    wire [31:0] mem_addr, mem_write_data, mem_read_data;

    // ──────────────────────────────────────────────────────────────────────
    // s00  IF bridge ↔ crossbar (read-only: AW/W/B tied inactive)
    // ──────────────────────────────────────────────────────────────────────
    wire [31:0] s00_araddr, s00_rdata;
    wire [1:0]  s00_rresp;
    wire        s00_arvalid, s00_arready, s00_rvalid, s00_rready;
    // unused write-side outputs from crossbar
    wire        s00_awready_nc, s00_wready_nc, s00_bvalid_nc;
    wire [1:0]  s00_bresp_nc;

    // ──────────────────────────────────────────────────────────────────────
    // s01  MEM bridge ↔ crossbar
    // ──────────────────────────────────────────────────────────────────────
    wire [31:0] s01_awaddr, s01_araddr, s01_wdata, s01_rdata;
    wire [3:0]  s01_wstrb;
    wire        s01_awvalid, s01_awready;
    wire        s01_wvalid,  s01_wready;
    wire [1:0]  s01_bresp;
    wire        s01_bvalid,  s01_bready;
    wire        s01_arvalid, s01_arready;
    wire [1:0]  s01_rresp;
    wire        s01_rvalid,  s01_rready;

    // ──────────────────────────────────────────────────────────────────────
    // s02  jtag_dtm (real DTM's SBA master) ↔ crossbar
    // ──────────────────────────────────────────────────────────────────────
    wire [31:0] s02_awaddr, s02_araddr, s02_wdata, s02_rdata;
    wire [3:0]  s02_wstrb;
    wire [2:0]  s02_awprot, s02_arprot;
    wire        s02_awvalid, s02_awready;
    wire        s02_wvalid,  s02_wready;
    wire [1:0]  s02_bresp;
    wire        s02_bvalid,  s02_bready;
    wire        s02_arvalid, s02_arready;
    wire [1:0]  s02_rresp;
    wire        s02_rvalid,  s02_rready;

    // ──────────────────────────────────────────────────────────────────────
    // m00  crossbar ↔ IMEM
    // ──────────────────────────────────────────────────────────────────────
    wire [31:0] m00_awaddr, m00_araddr, m00_wdata, m00_rdata;
    wire [3:0]  m00_wstrb;
    wire [2:0]  m00_awprot, m00_arprot;
    wire        m00_awvalid, m00_awready;
    wire        m00_wvalid,  m00_wready;
    wire [1:0]  m00_bresp;
    wire        m00_bvalid,  m00_bready;
    wire        m00_arvalid, m00_arready;
    wire [1:0]  m00_rresp;
    wire        m00_rvalid,  m00_rready;

    // ──────────────────────────────────────────────────────────────────────
    // m01  crossbar ↔ DMEM
    // ──────────────────────────────────────────────────────────────────────
    wire [31:0] m01_awaddr, m01_araddr, m01_wdata, m01_rdata;
    wire [3:0]  m01_wstrb;
    wire [2:0]  m01_awprot, m01_arprot;
    wire        m01_awvalid, m01_awready;
    wire        m01_wvalid,  m01_wready;
    wire [1:0]  m01_bresp;
    wire        m01_bvalid,  m01_bready;
    wire        m01_arvalid, m01_arready;
    wire [1:0]  m01_rresp;
    wire        m01_rvalid,  m01_rready;

    // ──────────────────────────────────────────────────────────────────────
    // m02  crossbar ↔ peripheral-bridge window (Tier 1 → Tier 2 pass-through)
    //
    // No separate bridge module: m02 is already AXI4-Lite with the same
    // widths as Tier 2's s00, so the wires below connect straight through.
    // ──────────────────────────────────────────────────────────────────────
    wire [31:0] m02_awaddr, m02_araddr, m02_wdata, m02_rdata;
    wire [3:0]  m02_wstrb;
    wire [2:0]  m02_awprot, m02_arprot;
    wire        m02_awvalid, m02_awready;
    wire        m02_wvalid,  m02_wready;
    wire [1:0]  m02_bresp;
    wire        m02_bvalid,  m02_bready;
    wire        m02_arvalid, m02_arready;
    wire [1:0]  m02_rresp;
    wire        m02_rvalid,  m02_rready;

    // ──────────────────────────────────────────────────────────────────────
    // m03  crossbar ↔ mac_accel (Phase 4)
    // ──────────────────────────────────────────────────────────────────────
    wire [31:0] m03_awaddr, m03_araddr, m03_wdata, m03_rdata;
    wire [3:0]  m03_wstrb;
    wire [2:0]  m03_awprot, m03_arprot;
    wire        m03_awvalid, m03_awready;
    wire        m03_wvalid,  m03_wready;
    wire [1:0]  m03_bresp;
    wire        m03_bvalid,  m03_bready;
    wire        m03_arvalid, m03_arready;
    wire [1:0]  m03_rresp;
    wire        m03_rvalid,  m03_rready;
    wire        mac_irq /* verilator public */;   // DONE & IRQ_EN; not routed to the 1-source PLIC yet

    // ──────────────────────────────────────────────────────────────────────
    // Tier 2 — p_m00 (UART), p_m01 (PLIC)
    // ──────────────────────────────────────────────────────────────────────
    wire [31:0] p_m00_awaddr, p_m00_araddr, p_m00_wdata, p_m00_rdata;
    wire [3:0]  p_m00_wstrb;
    wire [2:0]  p_m00_awprot, p_m00_arprot;
    wire        p_m00_awvalid, p_m00_awready;
    wire        p_m00_wvalid,  p_m00_wready;
    wire [1:0]  p_m00_bresp;
    wire        p_m00_bvalid,  p_m00_bready;
    wire        p_m00_arvalid, p_m00_arready;
    wire [1:0]  p_m00_rresp;
    wire        p_m00_rvalid,  p_m00_rready;

    wire [31:0] p_m01_awaddr, p_m01_araddr, p_m01_wdata, p_m01_rdata;
    wire [3:0]  p_m01_wstrb;
    wire [2:0]  p_m01_awprot, p_m01_arprot;
    wire        p_m01_awvalid, p_m01_awready;
    wire        p_m01_wvalid,  p_m01_wready;
    wire [1:0]  p_m01_bresp;
    wire        p_m01_bvalid,  p_m01_bready;
    wire        p_m01_arvalid, p_m01_arready;
    wire [1:0]  p_m01_rresp;
    wire        p_m01_rvalid,  p_m01_rready;

    wire        uart_irq /* verilator public */;
    // `verilator public` for the same reason as debug_halt/halt_req/
    // core_halted above: lets C++ harnesses log the PLIC->core interrupt
    // path directly for diagnostics (see sim_openocd_bridge.cpp).
    wire        plic_irq /* verilator public */;
    wire [31:0] plic_isr_vector_addr /* verilator public */;

    // ======================================================================
    // Instances
    // ======================================================================

    // ── RISC-V core ────────────────────────────────────────────────────────
    riscv_core cpu (
        .clk               (clk),
        .reset             (sys_reset),
        .if_addr           (if_addr),
        .if_instr          (if_instr),
        .mem_read          (mem_read),
        .mem_write         (mem_write),
        .core_addr         (mem_addr),
        .core_write_data   (mem_write_data),
        .core_read_data    (mem_read_data),
        .core_funct3       (mem_funct3),
        .core_stall        (core_stall),
        .halt_req          (halt_req),
        .core_halted       (core_halted),
        .irq_i             (plic_irq),
        .isr_vector_addr_i (plic_isr_vector_addr),
        // No NMI source exists in this SoC yet (see plic.v's header: real
        // PLICs don't generate NMIs, and no other module drives one) — tied
        // low rather than left as a dangling top-level pin, so the port
        // exists (per the task's port-shape requirement) without implying
        // a real NMI source is wired up.
        .nmi_i             (1'b0)
    );

    // ── Instruction-fetch AXI bridge (s00, read-only) ─────────────────────
    axi_if_bridge if_bridge (
        .clk         (clk),
        .reset       (reset),
        .pc          (if_addr),
        .instruction (if_instr),
        .if_stall    (if_stall),
        .mem_stall   (mem_stall),
        .araddr      (s00_araddr),
        .arvalid     (s00_arvalid),
        .arready     (s00_arready),
        .rdata       (s00_rdata),
        .rresp       (s00_rresp),
        .rvalid      (s00_rvalid),
        .rready      (s00_rready)
    );

    // ── Data-memory AXI bridge (s01) ───────────────────────────────────────
    axi_master_bridge mem_bridge (
        .clk             (clk),
        .reset           (reset),
        .mem_read        (mem_read_valid),   // gated by !if_stall
        .mem_write       (mem_write_valid),  // gated by !if_stall
        .core_addr       (mem_addr),
        .core_write_data (mem_write_data),
        .core_read_data  (mem_read_data),
        .core_funct3     (mem_funct3),
        .core_stall      (mem_stall),
        .awaddr          (s01_awaddr),
        .awvalid         (s01_awvalid),
        .awready         (s01_awready),
        .wdata           (s01_wdata),
        .wstrb           (s01_wstrb),
        .wvalid          (s01_wvalid),
        .wready          (s01_wready),
        .bresp           (s01_bresp),
        .bvalid          (s01_bvalid),
        .bready          (s01_bready),
        .araddr          (s01_araddr),
        .arvalid         (s01_arvalid),
        .arready         (s01_arready),
        .rdata           (s01_rdata),
        .rresp           (s01_rresp),
        .rvalid          (s01_rvalid),
        .rready          (s01_rready)
    );

    // ── Real JTAG DTM (s02) ─────────────────────────────────────────────────
    // Replaces jtag_dtm_stub.v. See jtag_dtm.v's header for what's adapted
    // from references/ vs. hand-written glue, and the architecture doc's
    // "Known Deviations" section for the simplified halt scheme.
    jtag_dtm jtag (
        .clk                (clk),
        .reset              (dm_reset),

        .tck_i              (tck_i),
        .tms_i              (tms_i),
        .trst_ni            (trst_ni),
        .td_i               (td_i),
        .td_o               (td_o),
        .tdo_oe_o           (tdo_oe_o),

        .debug_halt_o       (debug_halt),
        .sba_master_halt_o  (sba_master_halt),
        .core_halted_i      (core_halted),
        .ndmreset_o         (ndmreset),

        .m_axil_awaddr      (s02_awaddr),
        .m_axil_awprot      (s02_awprot),
        .m_axil_awvalid     (s02_awvalid),
        .m_axil_awready     (s02_awready),
        .m_axil_wdata       (s02_wdata),
        .m_axil_wstrb       (s02_wstrb),
        .m_axil_wvalid      (s02_wvalid),
        .m_axil_wready      (s02_wready),
        .m_axil_bresp       (s02_bresp),
        .m_axil_bvalid      (s02_bvalid),
        .m_axil_bready      (s02_bready),
        .m_axil_araddr      (s02_araddr),
        .m_axil_arprot      (s02_arprot),
        .m_axil_arvalid     (s02_arvalid),
        .m_axil_arready     (s02_arready),
        .m_axil_rdata       (s02_rdata),
        .m_axil_rresp       (s02_rresp),
        .m_axil_rvalid      (s02_rvalid),
        .m_axil_rready      (s02_rready)
    );

    // ── Tier 1: 3×4 AXI4-Lite crossbar (memory domain) ─────────────────────
    axil_crossbar_wrap_3x4 #(
        .DATA_WIDTH       (32),
        .ADDR_WIDTH       (32),
        .M_REGIONS        (1),
        // m00 = IMEM:  0x0000_0000, 64 KB (2^16 B)
        .M00_BASE_ADDR    (32'h0000_0000),
        .M00_ADDR_WIDTH   (32'd16),
        // m01 = DMEM:  0x0001_0000, 64 KB (2^16 B)
        .M01_BASE_ADDR    (32'h0001_0000),
        .M01_ADDR_WIDTH   (32'd16),
        // m02 = peripheral-bridge window: 0x1000_0000, big enough to cover
        // both Tier-2 slaves (UART @ +0x0, PLIC @ +0x1000)
        .M02_BASE_ADDR    (32'h1000_0000),
        .M02_ADDR_WIDTH   (32'd13),
        // m03 = MAC accelerator: 0x2000_0000, 64 KB (2^16 B) — see mac_accel.v
        .M03_BASE_ADDR    (32'h2000_0000),
        .M03_ADDR_WIDTH   (32'd16)
    ) xbar (
        .clk  (clk),
        .rst  (sys_reset),

        // s00 — IF bridge (read-only; write channels tied inactive)
        .s00_axil_awaddr  (32'b0),
        .s00_axil_awprot  (3'b0),
        .s00_axil_awvalid (1'b0),
        .s00_axil_awready (s00_awready_nc),
        .s00_axil_wdata   (32'b0),
        .s00_axil_wstrb   (4'b0),
        .s00_axil_wvalid  (1'b0),
        .s00_axil_wready  (s00_wready_nc),
        .s00_axil_bresp   (s00_bresp_nc),
        .s00_axil_bvalid  (s00_bvalid_nc),
        .s00_axil_bready  (1'b0),
        .s00_axil_araddr  (s00_araddr),
        .s00_axil_arprot  (3'b0),
        .s00_axil_arvalid (s00_arvalid),
        .s00_axil_arready (s00_arready),
        .s00_axil_rdata   (s00_rdata),
        .s00_axil_rresp   (s00_rresp),
        .s00_axil_rvalid  (s00_rvalid),
        .s00_axil_rready  (s00_rready),

        // s01 — MEM bridge
        .s01_axil_awaddr  (s01_awaddr),
        .s01_axil_awprot  (3'b0),
        .s01_axil_awvalid (s01_awvalid),
        .s01_axil_awready (s01_awready),
        .s01_axil_wdata   (s01_wdata),
        .s01_axil_wstrb   (s01_wstrb),
        .s01_axil_wvalid  (s01_wvalid),
        .s01_axil_wready  (s01_wready),
        .s01_axil_bresp   (s01_bresp),
        .s01_axil_bvalid  (s01_bvalid),
        .s01_axil_bready  (s01_bready),
        .s01_axil_araddr  (s01_araddr),
        .s01_axil_arprot  (3'b0),
        .s01_axil_arvalid (s01_arvalid),
        .s01_axil_arready (s01_arready),
        .s01_axil_rdata   (s01_rdata),
        .s01_axil_rresp   (s01_rresp),
        .s01_axil_rvalid  (s01_rvalid),
        .s01_axil_rready  (s01_rready),

        // s02 — jtag_dtm's SBA-AXI bridge
        .s02_axil_awaddr  (s02_awaddr),
        .s02_axil_awprot  (s02_awprot),
        .s02_axil_awvalid (s02_awvalid),
        .s02_axil_awready (s02_awready),
        .s02_axil_wdata   (s02_wdata),
        .s02_axil_wstrb   (s02_wstrb),
        .s02_axil_wvalid  (s02_wvalid),
        .s02_axil_wready  (s02_wready),
        .s02_axil_bresp   (s02_bresp),
        .s02_axil_bvalid  (s02_bvalid),
        .s02_axil_bready  (s02_bready),
        .s02_axil_araddr  (s02_araddr),
        .s02_axil_arprot  (s02_arprot),
        .s02_axil_arvalid (s02_arvalid),
        .s02_axil_arready (s02_arready),
        .s02_axil_rdata   (s02_rdata),
        .s02_axil_rresp   (s02_rresp),
        .s02_axil_rvalid  (s02_rvalid),
        .s02_axil_rready  (s02_rready),

        // m00 — IMEM
        .m00_axil_awaddr  (m00_awaddr),
        .m00_axil_awprot  (m00_awprot),
        .m00_axil_awvalid (m00_awvalid),
        .m00_axil_awready (m00_awready),
        .m00_axil_wdata   (m00_wdata),
        .m00_axil_wstrb   (m00_wstrb),
        .m00_axil_wvalid  (m00_wvalid),
        .m00_axil_wready  (m00_wready),
        .m00_axil_bresp   (m00_bresp),
        .m00_axil_bvalid  (m00_bvalid),
        .m00_axil_bready  (m00_bready),
        .m00_axil_araddr  (m00_araddr),
        .m00_axil_arprot  (m00_arprot),
        .m00_axil_arvalid (m00_arvalid),
        .m00_axil_arready (m00_arready),
        .m00_axil_rdata   (m00_rdata),
        .m00_axil_rresp   (m00_rresp),
        .m00_axil_rvalid  (m00_rvalid),
        .m00_axil_rready  (m00_rready),

        // m01 — DMEM
        .m01_axil_awaddr  (m01_awaddr),
        .m01_axil_awprot  (m01_awprot),
        .m01_axil_awvalid (m01_awvalid),
        .m01_axil_awready (m01_awready),
        .m01_axil_wdata   (m01_wdata),
        .m01_axil_wstrb   (m01_wstrb),
        .m01_axil_wvalid  (m01_wvalid),
        .m01_axil_wready  (m01_wready),
        .m01_axil_bresp   (m01_bresp),
        .m01_axil_bvalid  (m01_bvalid),
        .m01_axil_bready  (m01_bready),
        .m01_axil_araddr  (m01_araddr),
        .m01_axil_arprot  (m01_arprot),
        .m01_axil_arvalid (m01_arvalid),
        .m01_axil_arready (m01_arready),
        .m01_axil_rdata   (m01_rdata),
        .m01_axil_rresp   (m01_rresp),
        .m01_axil_rvalid  (m01_rvalid),
        .m01_axil_rready  (m01_rready),

        // m02 — peripheral-bridge window (feeds Tier 2, pass-through wires)
        .m02_axil_awaddr  (m02_awaddr),
        .m02_axil_awprot  (m02_awprot),
        .m02_axil_awvalid (m02_awvalid),
        .m02_axil_awready (m02_awready),
        .m02_axil_wdata   (m02_wdata),
        .m02_axil_wstrb   (m02_wstrb),
        .m02_axil_wvalid  (m02_wvalid),
        .m02_axil_wready  (m02_wready),
        .m02_axil_bresp   (m02_bresp),
        .m02_axil_bvalid  (m02_bvalid),
        .m02_axil_bready  (m02_bready),
        .m02_axil_araddr  (m02_araddr),
        .m02_axil_arprot  (m02_arprot),
        .m02_axil_arvalid (m02_arvalid),
        .m02_axil_arready (m02_arready),
        .m02_axil_rdata   (m02_rdata),
        .m02_axil_rresp   (m02_rresp),
        .m02_axil_rvalid  (m02_rvalid),
        .m02_axil_rready  (m02_rready),

        // m03 — mac_accel
        .m03_axil_awaddr  (m03_awaddr),
        .m03_axil_awprot  (m03_awprot),
        .m03_axil_awvalid (m03_awvalid),
        .m03_axil_awready (m03_awready),
        .m03_axil_wdata   (m03_wdata),
        .m03_axil_wstrb   (m03_wstrb),
        .m03_axil_wvalid  (m03_wvalid),
        .m03_axil_wready  (m03_wready),
        .m03_axil_bresp   (m03_bresp),
        .m03_axil_bvalid  (m03_bvalid),
        .m03_axil_bready  (m03_bready),
        .m03_axil_araddr  (m03_araddr),
        .m03_axil_arprot  (m03_arprot),
        .m03_axil_arvalid (m03_arvalid),
        .m03_axil_arready (m03_arready),
        .m03_axil_rdata   (m03_rdata),
        .m03_axil_rresp   (m03_rresp),
        .m03_axil_rvalid  (m03_rvalid),
        .m03_axil_rready  (m03_rready)
    );

    // ── IMEM — 64 KB instruction RAM (m00) ────────────────────────────────
    // Loaded by the testbench via hierarchy: dut.imem.mem[i]
    // m00_axil_a{w,r}addr[15:0] — upper bits guaranteed 0 for IMEM region
    axil_ram #(
        .DATA_WIDTH (32),
        .ADDR_WIDTH (16)
    ) imem (
        .clk            (clk),
        .rst            (reset),
        .s_axil_awaddr  (m00_awaddr[15:0]),
        .s_axil_awprot  (m00_awprot),
        .s_axil_awvalid (m00_awvalid),
        .s_axil_awready (m00_awready),
        .s_axil_wdata   (m00_wdata),
        .s_axil_wstrb   (m00_wstrb),
        .s_axil_wvalid  (m00_wvalid),
        .s_axil_wready  (m00_wready),
        .s_axil_bresp   (m00_bresp),
        .s_axil_bvalid  (m00_bvalid),
        .s_axil_bready  (m00_bready),
        .s_axil_araddr  (m00_araddr[15:0]),
        .s_axil_arprot  (m00_arprot),
        .s_axil_arvalid (m00_arvalid),
        .s_axil_arready (m00_arready),
        .s_axil_rdata   (m00_rdata),
        .s_axil_rresp   (m00_rresp),
        .s_axil_rvalid  (m00_rvalid),
        .s_axil_rready  (m00_rready)
    );

    // ── DMEM — 64 KB data RAM (m01) ───────────────────────────────────────
    // Address offset: m01_axil_a{w,r}addr[15:0] extracts the intra-region
    // offset (upper bits encode 0x0001, which the DMEM doesn't need to see)
    axil_ram #(
        .DATA_WIDTH (32),
        .ADDR_WIDTH (16)
    ) dmem (
        .clk            (clk),
        .rst            (reset),
        .s_axil_awaddr  (m01_awaddr[15:0]),
        .s_axil_awprot  (m01_awprot),
        .s_axil_awvalid (m01_awvalid),
        .s_axil_awready (m01_awready),
        .s_axil_wdata   (m01_wdata),
        .s_axil_wstrb   (m01_wstrb),
        .s_axil_wvalid  (m01_wvalid),
        .s_axil_wready  (m01_wready),
        .s_axil_bresp   (m01_bresp),
        .s_axil_bvalid  (m01_bvalid),
        .s_axil_bready  (m01_bready),
        .s_axil_araddr  (m01_araddr[15:0]),
        .s_axil_arprot  (m01_arprot),
        .s_axil_arvalid (m01_arvalid),
        .s_axil_arready (m01_arready),
        .s_axil_rdata   (m01_rdata),
        .s_axil_rresp   (m01_rresp),
        .s_axil_rvalid  (m01_rvalid),
        .s_axil_rready  (m01_rready)
    );

    // ── Tier 2: 1×2 AXI4-Lite crossbar (peripheral domain) ─────────────────
    // s00 fed directly by Tier 1's m02 (pass-through wires, no bridge
    // module — see m02 wire block comment above).
    axil_crossbar_wrap_1x2 #(
        .DATA_WIDTH     (32),
        .ADDR_WIDTH     (32),
        .M_REGIONS      (1),
        // m00 = UART: 0x1000_0000, 256 B (2^8 B)
        .M00_BASE_ADDR  (32'h1000_0000),
        .M00_ADDR_WIDTH (32'd8),
        // m01 = PLIC: 0x1000_1000, 4 KB (2^12 B)
        .M01_BASE_ADDR  (32'h1000_1000),
        .M01_ADDR_WIDTH (32'd12)
    ) periph_xbar (
        .clk (clk),
        .rst (sys_reset),

        // s00 — from Tier 1's m02
        .s00_axil_awaddr  (m02_awaddr),
        .s00_axil_awprot  (m02_awprot),
        .s00_axil_awvalid (m02_awvalid),
        .s00_axil_awready (m02_awready),
        .s00_axil_wdata   (m02_wdata),
        .s00_axil_wstrb   (m02_wstrb),
        .s00_axil_wvalid  (m02_wvalid),
        .s00_axil_wready  (m02_wready),
        .s00_axil_bresp   (m02_bresp),
        .s00_axil_bvalid  (m02_bvalid),
        .s00_axil_bready  (m02_bready),
        .s00_axil_araddr  (m02_araddr),
        .s00_axil_arprot  (m02_arprot),
        .s00_axil_arvalid (m02_arvalid),
        .s00_axil_arready (m02_arready),
        .s00_axil_rdata   (m02_rdata),
        .s00_axil_rresp   (m02_rresp),
        .s00_axil_rvalid  (m02_rvalid),
        .s00_axil_rready  (m02_rready),

        // m00 — UART
        .m00_axil_awaddr  (p_m00_awaddr),
        .m00_axil_awprot  (p_m00_awprot),
        .m00_axil_awvalid (p_m00_awvalid),
        .m00_axil_awready (p_m00_awready),
        .m00_axil_wdata   (p_m00_wdata),
        .m00_axil_wstrb   (p_m00_wstrb),
        .m00_axil_wvalid  (p_m00_wvalid),
        .m00_axil_wready  (p_m00_wready),
        .m00_axil_bresp   (p_m00_bresp),
        .m00_axil_bvalid  (p_m00_bvalid),
        .m00_axil_bready  (p_m00_bready),
        .m00_axil_araddr  (p_m00_araddr),
        .m00_axil_arprot  (p_m00_arprot),
        .m00_axil_arvalid (p_m00_arvalid),
        .m00_axil_arready (p_m00_arready),
        .m00_axil_rdata   (p_m00_rdata),
        .m00_axil_rresp   (p_m00_rresp),
        .m00_axil_rvalid  (p_m00_rvalid),
        .m00_axil_rready  (p_m00_rready),

        // m01 — PLIC
        .m01_axil_awaddr  (p_m01_awaddr),
        .m01_axil_awprot  (p_m01_awprot),
        .m01_axil_awvalid (p_m01_awvalid),
        .m01_axil_awready (p_m01_awready),
        .m01_axil_wdata   (p_m01_wdata),
        .m01_axil_wstrb   (p_m01_wstrb),
        .m01_axil_wvalid  (p_m01_wvalid),
        .m01_axil_wready  (p_m01_wready),
        .m01_axil_bresp   (p_m01_bresp),
        .m01_axil_bvalid  (p_m01_bvalid),
        .m01_axil_bready  (p_m01_bready),
        .m01_axil_araddr  (p_m01_araddr),
        .m01_axil_arprot  (p_m01_arprot),
        .m01_axil_arvalid (p_m01_arvalid),
        .m01_axil_arready (p_m01_arready),
        .m01_axil_rdata   (p_m01_rdata),
        .m01_axil_rresp   (p_m01_rresp),
        .m01_axil_rvalid  (p_m01_rvalid),
        .m01_axil_rready  (p_m01_rready)
    );

    // ── UART — AXI4-Lite UART slave (Tier 2, m00) ──────────────────────────
    uart_axil #(
        .DATA_WIDTH    (32),
        .ADDR_WIDTH    (8)
    ) uart0 (
        .clk            (clk),
        .rst            (sys_reset),
        .s_axil_awaddr  (p_m00_awaddr[7:0]),
        .s_axil_awprot  (p_m00_awprot),
        .s_axil_awvalid (p_m00_awvalid),
        .s_axil_awready (p_m00_awready),
        .s_axil_wdata   (p_m00_wdata),
        .s_axil_wstrb   (p_m00_wstrb),
        .s_axil_wvalid  (p_m00_wvalid),
        .s_axil_wready  (p_m00_wready),
        .s_axil_bresp   (p_m00_bresp),
        .s_axil_bvalid  (p_m00_bvalid),
        .s_axil_bready  (p_m00_bready),
        .s_axil_araddr  (p_m00_araddr[7:0]),
        .s_axil_arprot  (p_m00_arprot),
        .s_axil_arvalid (p_m00_arvalid),
        .s_axil_arready (p_m00_arready),
        .s_axil_rdata   (p_m00_rdata),
        .s_axil_rresp   (p_m00_rresp),
        .s_axil_rvalid  (p_m00_rvalid),
        .s_axil_rready  (p_m00_rready),
        .rxd            (uart_rxd),
        .txd            (uart_txd),
        .irq            (uart_irq)
    );

    // ── PLIC — AXI4-Lite interrupt controller (Tier 2, m01) ────────────────
    // irq_o/isr_vector_addr_o now feed straight into cpu's irq_i/
    // isr_vector_addr_i above.
    plic #(
        .DATA_WIDTH (32),
        .ADDR_WIDTH (8)
    ) plic0 (
        .clk            (clk),
        .rst            (sys_reset),
        .s_axil_awaddr  (p_m01_awaddr[7:0]),
        .s_axil_awprot  (p_m01_awprot),
        .s_axil_awvalid (p_m01_awvalid),
        .s_axil_awready (p_m01_awready),
        .s_axil_wdata   (p_m01_wdata),
        .s_axil_wstrb   (p_m01_wstrb),
        .s_axil_wvalid  (p_m01_wvalid),
        .s_axil_wready  (p_m01_wready),
        .s_axil_bresp   (p_m01_bresp),
        .s_axil_bvalid  (p_m01_bvalid),
        .s_axil_bready  (p_m01_bready),
        .s_axil_araddr  (p_m01_araddr[7:0]),
        .s_axil_arprot  (p_m01_arprot),
        .s_axil_arvalid (p_m01_arvalid),
        .s_axil_arready (p_m01_arready),
        .s_axil_rdata   (p_m01_rdata),
        .s_axil_rresp   (p_m01_rresp),
        .s_axil_rvalid  (p_m01_rvalid),
        .s_axil_rready  (p_m01_rready),
        .intr_src_1        (uart_irq),
        .irq_o             (plic_irq),
        .isr_vector_addr_o (plic_isr_vector_addr)
    );

    // ── MAC accelerator — AXI4-Lite slave (Tier 1, m03) ────────────────────
    // m03_axil_a{w,r}addr[15:0] is the intra-window offset (upper bits
    // encode 0x2000, which the accelerator decodes on addr[15:12] only).
    mac_accel #(
        .ROWS       (8),
        .COLS       (8),
        .DW         (8),
        .ACC_W      (32),
        .ADDR_WIDTH (16),
        .DATA_WIDTH (32)
    ) mac0 (
        .clk            (clk),
        .rst            (sys_reset),
        .s_axil_awaddr  (m03_awaddr[15:0]),
        .s_axil_awprot  (m03_awprot),
        .s_axil_awvalid (m03_awvalid),
        .s_axil_awready (m03_awready),
        .s_axil_wdata   (m03_wdata),
        .s_axil_wstrb   (m03_wstrb),
        .s_axil_wvalid  (m03_wvalid),
        .s_axil_wready  (m03_wready),
        .s_axil_bresp   (m03_bresp),
        .s_axil_bvalid  (m03_bvalid),
        .s_axil_bready  (m03_bready),
        .s_axil_araddr  (m03_araddr[15:0]),
        .s_axil_arprot  (m03_arprot),
        .s_axil_arvalid (m03_arvalid),
        .s_axil_arready (m03_arready),
        .s_axil_rdata   (m03_rdata),
        .s_axil_rresp   (m03_rresp),
        .s_axil_rvalid  (m03_rvalid),
        .s_axil_rready  (m03_rready),
        .irq_o          (mac_irq)
    );

endmodule
