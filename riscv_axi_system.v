// Language: Verilog 2001
`timescale 1ns/1ps

/*
 * riscv_axi_system — 3×3 AXI4-Lite SoC.
 *
 * Block diagram:
 *
 *   ┌──────────────┐        ┌──────────────────────────┐
 *   │  riscv_core  │        │  axil_crossbar_wrap_3x3  │
 *   │              │ IF AXI │                          │ m00 │ IMEM axil_ram
 *   │  if_addr ────┼──────► │ s00 (IF bridge)          ├────►│ 0x0000_0000 64KB
 *   │  if_instr ◄──┼────────┤                          │
 *   │              │        │                          │ m01 │ DMEM axil_ram
 *   │  mem_*  ─────┼──────► │ s01 (MEM bridge)         ├────►│ 0x0001_0000 64KB
 *   │              │        │                          │
 *   │  core_stall◄─┼──────  │ s02 (JTAG DTM stub)     │ m02 │ uart_axil
 *   └──────────────┘        │      (passive)           ├────►│ 0x1000_0000 256B
 *                           └──────────────────────────┘
 *
 * Address map:
 *   0x0000_0000 – 0x0000_FFFF   64 KB  IMEM  (instruction fetch)
 *   0x0001_0000 – 0x0001_FFFF   64 KB  DMEM  (data load/store)
 *   0x1000_0000 – 0x1000_00FF  256 B   UART  (AXI4-Lite UART)
 *
 * Stall logic:
 *   core_stall = if_stall | mem_stall
 *   The PC (and reg-file writes) are frozen while either bridge is busy.
 */
module riscv_axi_system (
    input  wire clk,
    input  wire reset,
    output wire uart_txd,
    input  wire uart_rxd
);

    // ──────────────────────────────────────────────────────────────────────
    // Stall wires
    // ──────────────────────────────────────────────────────────────────────
    wire if_stall, mem_stall;
    wire core_stall = if_stall | mem_stall;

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
    // s02  JTAG stub ↔ crossbar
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
    // m02  crossbar ↔ UART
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

    // ======================================================================
    // Instances
    // ======================================================================

    // ── RISC-V core ────────────────────────────────────────────────────────
    riscv_core cpu (
        .clk             (clk),
        .reset           (reset),
        .if_addr         (if_addr),
        .if_instr        (if_instr),
        .mem_read        (mem_read),
        .mem_write       (mem_write),
        .core_addr       (mem_addr),
        .core_write_data (mem_write_data),
        .core_read_data  (mem_read_data),
        .core_funct3     (mem_funct3),
        .core_stall      (core_stall)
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

    // ── JTAG DTM stub (s02) ────────────────────────────────────────────────
    jtag_dtm_stub jtag (
        .clk            (clk),
        .rst            (reset),
        .m_axil_awaddr  (s02_awaddr),
        .m_axil_awprot  (s02_awprot),
        .m_axil_awvalid (s02_awvalid),
        .m_axil_awready (s02_awready),
        .m_axil_wdata   (s02_wdata),
        .m_axil_wstrb   (s02_wstrb),
        .m_axil_wvalid  (s02_wvalid),
        .m_axil_wready  (s02_wready),
        .m_axil_bresp   (s02_bresp),
        .m_axil_bvalid  (s02_bvalid),
        .m_axil_bready  (s02_bready),
        .m_axil_araddr  (s02_araddr),
        .m_axil_arprot  (s02_arprot),
        .m_axil_arvalid (s02_arvalid),
        .m_axil_arready (s02_arready),
        .m_axil_rdata   (s02_rdata),
        .m_axil_rresp   (s02_rresp),
        .m_axil_rvalid  (s02_rvalid),
        .m_axil_rready  (s02_rready)
    );

    // ── 3×3 AXI4-Lite crossbar ─────────────────────────────────────────────
    axil_crossbar_wrap_3x3 #(
        .DATA_WIDTH       (32),
        .ADDR_WIDTH       (32),
        .M_REGIONS        (1),
        // m00 = IMEM:  0x0000_0000, 64 KB (2^16 B)
        .M00_BASE_ADDR    (32'h0000_0000),
        .M00_ADDR_WIDTH   (32'd16),
        // m01 = DMEM:  0x0001_0000, 64 KB (2^16 B)
        .M01_BASE_ADDR    (32'h0001_0000),
        .M01_ADDR_WIDTH   (32'd16),
        // m02 = UART:  0x1000_0000, 256 B (2^8 B)
        .M02_BASE_ADDR    (32'h1000_0000),
        .M02_ADDR_WIDTH   (32'd8)
    ) xbar (
        .clk  (clk),
        .rst  (reset),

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

        // s02 — JTAG stub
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

        // m02 — UART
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
        .m02_axil_rready  (m02_rready)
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

    // ── UART — AXI4-Lite UART slave (m02) ─────────────────────────────────
    uart_axil #(
        .DATA_WIDTH    (32),
        .ADDR_WIDTH    (8)
    ) uart0 (
        .clk            (clk),
        .rst            (reset),
        .s_axil_awaddr  (m02_awaddr[7:0]),
        .s_axil_awprot  (m02_awprot),
        .s_axil_awvalid (m02_awvalid),
        .s_axil_awready (m02_awready),
        .s_axil_wdata   (m02_wdata),
        .s_axil_wstrb   (m02_wstrb),
        .s_axil_wvalid  (m02_wvalid),
        .s_axil_wready  (m02_wready),
        .s_axil_bresp   (m02_bresp),
        .s_axil_bvalid  (m02_bvalid),
        .s_axil_bready  (m02_bready),
        .s_axil_araddr  (m02_araddr[7:0]),
        .s_axil_arprot  (m02_arprot),
        .s_axil_arvalid (m02_arvalid),
        .s_axil_arready (m02_arready),
        .s_axil_rdata   (m02_rdata),
        .s_axil_rresp   (m02_rresp),
        .s_axil_rvalid  (m02_rvalid),
        .s_axil_rready  (m02_rready),
        .rxd            (uart_rxd),
        .txd            (uart_txd)
    );

endmodule
