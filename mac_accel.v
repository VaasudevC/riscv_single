// Language: Verilog 2001
`timescale 1ns/1ps

/*
 * mac_accel — AXI4-Lite-mapped integer MAC accelerator (Phase 4).
 *
 * Wraps mac_array.v (ROWS×COLS output-stationary int8 MAC grid, 32-bit
 * accumulators) with the four local SRAMs it feeds from, a 4-deep command
 * FIFO, the engine FSM that walks a K×N vector-matrix product through the
 * array one ROWS×COLS block per cycle, and a small control/status register
 * file — everything the RISC-V core needs to run one fully-connected layer
 * (y = W·a + b, optional ReLU + requantise) with a handful of stores and
 * one poll.
 *
 * The one primitive it executes ("command") is:
 *     for n in 0..N-1:  acc[n] = (BIAS_EN ? bias[n] : 0) + Σ_{k<K} W[n][k]·a_src[k]
 *                       result[n] = acc[n]                              (int32)
 *                       if ACT_WB: a_dst[n] = sat8( relu?( acc[n] >>> SHIFT ) ) (int8)
 * A 2-layer MLP is therefore two commands; because the FIFO holds whole
 * descriptors, software can queue both and poll DONE once.
 *
 * ── Address map (ADDR_WIDTH=16 → one 64 KB window; decode on addr[15:12]) ──
 *   0x0000  regs      (word-indexed on addr[7:2], see REG_* below)
 *   0x1000  ACT0      1 KB  int8[A_BYTES]   activation buffer 0
 *   0x1400  ACT1      1 KB  int8[A_BYTES]   activation buffer 1   (addr[10] picks the buffer)
 *   0x2000  RESULT    256 B int32[N_MAX]    read-only (writes → SLVERR)
 *   0x3000  BIAS      256 B int32[N_MAX]
 *   0x8000  WEIGHT    32 KB int8            addr[15]=1; 512 rows × 64 B
 *
 * ── Register file ──
 *   0x00 CTRL      W1P[0] START — push {K,N,WBASE,FLAGS} into the command FIFO
 *                  W1P[1] SOFT_RESET — flush FIFO, abort engine, clear sticky
 *                         status + counters (memories and CFG_* untouched)
 *                  RW [4] IRQ_EN
 *   0x04 STATUS    R  [0] BUSY  (engine not IDLE, or FIFO non-empty)
 *                  RW1C[1] DONE (set when the engine returns to IDLE with the FIFO
 *                         empty; cleared by START or by writing 1)
 *                  R  [2] FIFO_EMPTY   R[3] FIFO_FULL
 *                  RW1C[4] OVF (sticky accumulator overflow, from mac_array.ovf)
 *                  RW1C[5] CMD_DROPPED (START written while FIFO_FULL — the push
 *                         is discarded and the write gets BRESP=SLVERR)
 *                  R  [10:8] FIFO_COUNT   R[15:12] engine state   R[16] IRQ line
 *   0x08 CFG_K     RW [10:0] K, inputs per output  (0..A_BYTES; 0 → acc = bias only)
 *   0x0C CFG_N     RW [6:0]  N, outputs            (0..N_MAX;   0 → nothing stored)
 *   0x10 CFG_WBASE RW [8:0]  first weight-SRAM row (64 B units) of this layer
 *   0x14 CFG_FLAGS RW [0] BIAS_EN [1] RELU [2] ACT_WB [3] ACT_SRC [4] ACT_DST
 *                     [12:8] SHIFT (arithmetic right shift before saturation)
 *   0x18 CYCLE_LO  R  free-running 64-bit cycle counter (cleared by reset/SOFT_RESET)
 *   0x1C CYCLE_HI  R
 *   0x20 BUSY_CYC  R  cycles the engine has spent outside IDLE since reset/SOFT_RESET
 *   0x24 ID        R  {8'hAC, ROWS[7:0], COLS[7:0], 8'h01}
 *   0x28 CMD_COUNT R  commands retired since reset/SOFT_RESET
 *   CFG_* are sampled at the moment START is written (they travel in the
 *   FIFO entry), so software may rewrite them for the next layer while the
 *   previous one is still running.
 *
 * ── Weight SRAM layout the engine expects (the driver must marshal into it) ──
 *   The layer whose first row is WBASE, with CH = ceil(K/COLS) chunks, has its
 *   weights stored tile-major:   row(t, c) = WBASE + t*CH + c
 *   and inside that 64-byte row, byte (r*COLS + col) = W[t*ROWS + r][c*COLS + col].
 *   Rows for outputs ≥ N in the last tile are read but their results are
 *   discarded, so they may hold anything.  A layer therefore occupies
 *   ceil(N/ROWS)*CH rows; the row index wraps modulo W_ROWS (no bounds check).
 *
 * ── Engine FSM ──
 *   IDLE ─(FIFO non-empty)→ LOAD → TILE_INIT → TILE_INIT2 → STREAM ─(last chunk)→
 *   DRAIN ─(acc_done)→ STORE ×ROWS → NEXT ─(more tiles)→ TILE_INIT
 *                                          └─(last tile)→ IDLE
 *   Per tile that is 2 + CH + (pipeline drain, 4) + ROWS + 1 cycles; LOAD adds
 *   one per command.  The C++ scoreboard checks BUSY_CYC against exactly this
 *   formula — see sim_mac_accel.cpp.
 *
 * ── Memory ports ──
 *   Every SRAM has one AXI port (32-bit, byte strobes) and one engine port:
 *   WEIGHT engine port is read-only and ROWS*COLS*DW (=512) bits wide; ACT's
 *   engine port is a single read-first R/W port (reads in STREAM, byte writes
 *   in STORE — never both); BIAS engine port read-only, ROWS*ACC_W wide;
 *   RESULT engine port write-only.  No arbitration: software must not touch
 *   WEIGHT/ACT/BIAS while BUSY (the AXI side always wins the write, the engine
 *   just sees whatever is there).
 *
 * AXI4-Lite slave style is plic.v's: independent AW/W latches with one
 * outstanding write, and a 1-cycle-latency read whose ARREADY is a pulse.
 */
module mac_accel #(
    parameter ROWS       = 8,
    parameter COLS       = 8,
    parameter DW         = 8,
    parameter ACC_W      = 32,
    parameter ADDR_WIDTH = 16,
    parameter DATA_WIDTH = 32,
    parameter STRB_WIDTH = DATA_WIDTH/8,
    parameter W_ROWS     = 512,   // weight SRAM rows of ROWS*COLS bytes (512 × 64 B = 32 KB)
    parameter A_BYTES    = 1024,  // bytes per activation buffer (two buffers)
    parameter N_MAX      = 64,    // result/bias entries
    parameter CMD_DEPTH  = 4      // command FIFO depth (power of two)
)(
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

    // Level interrupt: DONE & IRQ_EN.  Not wired to the (single-source)
    // PLIC in riscv_axi_system.v yet — exposed so it can be.
    output wire                   irq_o
);
    // ── Derived geometry ─────────────────────────────────────────────────
    localparam W_ROW_BITS  = ROWS*COLS*DW;          // 512
    localparam W_ROW_BYTES = W_ROW_BITS/8;          // 64
    localparam W_ROW_SH    = $clog2(W_ROW_BYTES);   // 6
    localparam W_ROW_AW    = $clog2(W_ROWS);        // 9
    localparam W_LANE_AW   = W_ROW_SH - 2;          // 4  (32-bit words per row)

    localparam A_ROW_BITS  = COLS*DW;               // 64
    localparam A_ROW_BYTES = A_ROW_BITS/8;          // 8
    localparam A_ROW_SH    = $clog2(A_ROW_BYTES);   // 3
    localparam A_ROWS_BUF  = A_BYTES/A_ROW_BYTES;   // 128 rows per buffer
    localparam A_BUF_AW    = $clog2(A_ROWS_BUF);    // 7
    localparam A_ROW_AW    = A_BUF_AW + 1;          // 8  (bit 7 = buffer select)
    localparam A_BUF_SH    = $clog2(A_BYTES);       // 10 (AXI address bit selecting the buffer)
    localparam A_LANE_AW   = A_ROW_SH - 2;          // 1  (32-bit words per row)
    localparam A_IDX_AW    = $clog2(A_BYTES);       // 10 (byte index within a buffer)

    localparam B_ROW_BITS  = ROWS*ACC_W;            // 256
    localparam B_ROW_BYTES = B_ROW_BITS/8;          // 32
    localparam B_ROW_SH    = $clog2(B_ROW_BYTES);   // 5
    localparam B_ROWS      = N_MAX/ROWS;            // 8
    localparam B_ROW_AW    = $clog2(B_ROWS);        // 3
    localparam B_LANE_AW   = B_ROW_SH - 2;          // 3

    localparam R_AW        = $clog2(N_MAX);         // 6
    localparam K_W         = $clog2(A_BYTES) + 1;   // 11 — K up to A_BYTES inclusive
    localparam N_W         = $clog2(N_MAX) + 1;     // 7
    localparam CH_W        = K_W;                   // chunk counter width
    localparam T_W         = N_W;                   // tile counter width
    localparam CMD_AW      = $clog2(CMD_DEPTH);     // 2
    localparam FLAGS_W     = 13;
    localparam CMD_W       = FLAGS_W + W_ROW_AW + N_W + K_W;  // 40

    // Register word indices (addr[7:2])
    localparam REG_CTRL    = 6'h00;
    localparam REG_STATUS  = 6'h01;
    localparam REG_K       = 6'h02;
    localparam REG_N       = 6'h03;
    localparam REG_WBASE   = 6'h04;
    localparam REG_FLAGS   = 6'h05;
    localparam REG_CYC_LO  = 6'h06;
    localparam REG_CYC_HI  = 6'h07;
    localparam REG_BUSYCYC = 6'h08;
    localparam REG_ID      = 6'h09;
    localparam REG_CMDCNT  = 6'h0A;

    // Engine states (also visible in STATUS[15:12])
    localparam S_IDLE       = 4'd0;
    localparam S_LOAD       = 4'd1;
    localparam S_TILE_INIT  = 4'd2;
    localparam S_TILE_INIT2 = 4'd3;
    localparam S_STREAM     = 4'd4;
    localparam S_DRAIN      = 4'd5;
    localparam S_STORE      = 4'd6;
    localparam S_NEXT       = 4'd7;

    // ── SRAMs ────────────────────────────────────────────────────────────
    reg [W_ROW_BITS-1:0] wmem [0:W_ROWS-1]      /* verilator public */;
    reg [A_ROW_BITS-1:0] amem [0:2*A_ROWS_BUF-1] /* verilator public */;
    reg [B_ROW_BITS-1:0] bmem [0:B_ROWS-1]      /* verilator public */;
    reg [ACC_W-1:0]      rmem [0:N_MAX-1]       /* verilator public */;

    // ── Control / status ─────────────────────────────────────────────────
    reg              irq_en;
    reg              soft_reset;      // 1-cycle pulse
    reg              done, ovf_sticky, cmd_dropped;
    reg [K_W-1:0]    cfg_k;
    reg [N_W-1:0]    cfg_n;
    reg [W_ROW_AW-1:0] cfg_wbase;
    reg [FLAGS_W-1:0]  cfg_flags;
    reg [63:0]       cycle_cnt;
    reg [31:0]       busy_cnt;
    reg [31:0]       cmd_cnt;
    wire             eng_rst = rst | soft_reset;

    // ── Command FIFO ─────────────────────────────────────────────────────
    reg [CMD_W-1:0]  cmdq [0:CMD_DEPTH-1];
    reg [CMD_AW-1:0] cq_wr, cq_rd;
    reg [CMD_AW:0]   cq_cnt /* verilator public */;
    wire             cq_empty = (cq_cnt == 0);
    wire             cq_full  = (cq_cnt == CMD_DEPTH);
    wire [CMD_W-1:0] cq_head  = cmdq[cq_rd];

    // ── Engine registers ─────────────────────────────────────────────────
    reg [3:0]        state /* verilator public */;
    reg [K_W-1:0]    cur_k;
    reg [N_W-1:0]    cur_n;
    reg [W_ROW_AW-1:0] cur_wbase;
    reg [FLAGS_W-1:0]  cur_flags;
    wire             f_bias_en = cur_flags[0];
    wire             f_relu    = cur_flags[1];
    wire             f_act_wb  = cur_flags[2];
    wire             f_act_src = cur_flags[3];
    wire             f_act_dst = cur_flags[4];
    wire [4:0]       f_shift   = cur_flags[12:8];

    reg [CH_W-1:0]   chunks;        // ceil(K/COLS), min 1
    reg [T_W-1:0]    tiles;         // ceil(N/ROWS), min 1
    reg [COLS-1:0]   last_mask;     // lanes valid in the final chunk
    reg [CH_W-1:0]   chunk;
    reg [T_W-1:0]    tile;
    reg [W_ROW_AW-1:0] row_base;    // cur_wbase + tile*chunks, kept incrementally
    reg [N_W-1:0]    n_base;        // tile*ROWS
    reg [$clog2(ROWS)-1:0] st_r;    // STORE row counter

    // Stage-0 (SRAM output) registers feeding mac_array
    reg [W_ROW_BITS-1:0] w_row;
    reg [A_ROW_BITS-1:0] a_row;
    reg [B_ROW_BITS-1:0] b_row;
    reg                  p0_valid, p0_last;
    reg [COLS-1:0]       p0_mask;

    // Result-write strobe, public so the C++ scoreboard can watch it
    // cycle by cycle.
    reg                  res_we   /* verilator public */;
    reg [R_AW-1:0]       res_idx  /* verilator public */;
    reg [ACC_W-1:0]      res_data /* verilator public */;

    // ── MAC array ────────────────────────────────────────────────────────
    wire [A_ROW_BITS-1:0]  a_masked;
    wire [ROWS*ACC_W-1:0]  acc_flat, acc_init_flat;
    wire                   acc_done, arr_ovf;
    wire                   acc_load = (state == S_TILE_INIT2);

    genvar gc, gr;
    generate
        for (gc = 0; gc < COLS; gc = gc + 1) begin : g_mask
            assign a_masked[gc*DW +: DW] = p0_mask[gc] ? a_row[gc*DW +: DW] : {DW{1'b0}};
        end
        for (gr = 0; gr < ROWS; gr = gr + 1) begin : g_init
            assign acc_init_flat[gr*ACC_W +: ACC_W] = f_bias_en ? b_row[gr*ACC_W +: ACC_W] : {ACC_W{1'b0}};
        end
    endgenerate

    mac_array #(
        .ROWS(ROWS), .COLS(COLS), .DW(DW), .ACC_W(ACC_W)
    ) array (
        .clk           (clk),
        .rst           (eng_rst),
        .in_valid      (p0_valid),
        .in_last       (p0_last),
        .w_flat        (w_row),
        .a_flat        (a_masked),
        .acc_load      (acc_load),
        .acc_init_flat (acc_init_flat),
        .acc_flat      (acc_flat),
        .acc_done      (acc_done),
        .ovf           (arr_ovf)
    );

    // ── Requantisation: sat8( relu?( acc >>> shift ) ) ───────────────────
    function [DW-1:0] requant;
        input signed [ACC_W-1:0] acc;
        input [4:0]              sh;
        input                    relu;
        reg   signed [ACC_W-1:0] s;
        begin
            s = acc >>> sh;
            if (relu && s < 0)            s = 0;
            if (s > 127)                  requant = 8'h7F;
            else if (s < -128)            requant = 8'h80;
            else                          requant = s[DW-1:0];
        end
    endfunction

    // ── AXI write channel (plic.v style) ─────────────────────────────────
    reg                   aw_valid_r, w_valid_r, bvalid_r;
    reg [ADDR_WIDTH-1:0]  aw_addr_r;
    reg [DATA_WIDTH-1:0]  w_data_r;
    reg [STRB_WIDTH-1:0]  w_strb_r;
    reg [1:0]             bresp_r;

    assign s_axil_awready = !aw_valid_r;
    assign s_axil_wready  = !w_valid_r;
    assign s_axil_bvalid  = bvalid_r;
    assign s_axil_bresp   = bresp_r;
    wire   wr_en = aw_valid_r && w_valid_r && (!bvalid_r || s_axil_bready);

    wire [3:0] wr_region = aw_addr_r[15:12];
    wire       wr_is_weight = aw_addr_r[15];
    wire       wr_is_regs   = (wr_region == 4'h0);
    wire       wr_is_act    = (wr_region == 4'h1) && !aw_addr_r[11];
    wire       wr_is_result = (wr_region == 4'h2);
    wire       wr_is_bias   = (wr_region == 4'h3);
    wire [5:0] wr_reg       = aw_addr_r[7:2];

    // ── AXI read channel ─────────────────────────────────────────────────
    reg                   arready_r, rvalid_r;
    reg [DATA_WIDTH-1:0]  rdata_r;
    assign s_axil_arready = arready_r;
    assign s_axil_rvalid  = rvalid_r;
    assign s_axil_rdata   = rdata_r;
    assign s_axil_rresp   = 2'b00;
    wire   rd_en = s_axil_arvalid && !arready_r && (!rvalid_r || s_axil_rready);

    wire [3:0] rd_region = s_axil_araddr[15:12];
    wire [5:0] rd_reg    = s_axil_araddr[7:2];

    // Word-lane helpers for the wide memories
    wire [W_ROW_AW-1:0]  wr_w_row  = aw_addr_r[W_ROW_SH +: W_ROW_AW];
    wire [W_LANE_AW-1:0] wr_w_lane = aw_addr_r[2 +: W_LANE_AW];
    wire [W_ROW_AW-1:0]  rd_w_row  = s_axil_araddr[W_ROW_SH +: W_ROW_AW];
    wire [W_LANE_AW-1:0] rd_w_lane = s_axil_araddr[2 +: W_LANE_AW];

    wire [A_ROW_AW-1:0]  wr_a_row  = aw_addr_r[A_ROW_SH +: A_ROW_AW];
    wire [A_LANE_AW-1:0] wr_a_lane = aw_addr_r[2 +: A_LANE_AW];
    wire [A_ROW_AW-1:0]  rd_a_row  = s_axil_araddr[A_ROW_SH +: A_ROW_AW];
    wire [A_LANE_AW-1:0] rd_a_lane = s_axil_araddr[2 +: A_LANE_AW];

    wire [B_ROW_AW-1:0]  wr_b_row  = aw_addr_r[B_ROW_SH +: B_ROW_AW];
    wire [B_LANE_AW-1:0] wr_b_lane = aw_addr_r[2 +: B_LANE_AW];
    wire [B_ROW_AW-1:0]  rd_b_row  = s_axil_araddr[B_ROW_SH +: B_ROW_AW];
    wire [B_LANE_AW-1:0] rd_b_lane = s_axil_araddr[2 +: B_LANE_AW];

    wire [R_AW-1:0]      rd_r_idx  = s_axil_araddr[2 +: R_AW];

    // ── Memory AXI-port writes (byte strobes) ────────────────────────────
    integer bi;
    always @(posedge clk) begin
        if (wr_en && wr_is_weight) begin
            for (bi = 0; bi < STRB_WIDTH; bi = bi + 1)
                if (w_strb_r[bi])
                    wmem[wr_w_row][wr_w_lane*DATA_WIDTH + bi*8 +: 8] <= w_data_r[bi*8 +: 8];
        end
        if (wr_en && wr_is_bias) begin
            for (bi = 0; bi < STRB_WIDTH; bi = bi + 1)
                if (w_strb_r[bi])
                    bmem[wr_b_row][wr_b_lane*DATA_WIDTH + bi*8 +: 8] <= w_data_r[bi*8 +: 8];
        end
    end

    // ACT: AXI port (separate always block = separate physical port)
    always @(posedge clk) begin
        if (wr_en && wr_is_act) begin
            for (bi = 0; bi < STRB_WIDTH; bi = bi + 1)
                if (w_strb_r[bi])
                    amem[wr_a_row][wr_a_lane*DATA_WIDTH + bi*8 +: 8] <= w_data_r[bi*8 +: 8];
        end
    end

    // ── Engine memory ports ──────────────────────────────────────────────
    // ACT engine port: one read-first R/W port.  Address is the STREAM read
    // row while streaming, the STORE write row otherwise.
    wire [N_W-1:0]      st_n      = n_base + {{(N_W-$clog2(ROWS)){1'b0}}, st_r};
    wire [A_IDX_AW-1:0] st_n_idx  = {{(A_IDX_AW-N_W){1'b0}}, st_n};   // byte index inside the dst buffer
    wire                st_valid  = (st_n < cur_n);
    wire [A_ROW_AW-1:0] eng_a_addr = (state == S_STREAM)
                                   ? {f_act_src, chunk[A_BUF_AW-1:0]}
                                   : {f_act_dst, st_n_idx[A_IDX_AW-1:A_ROW_SH]};
    wire [A_ROW_SH-1:0] eng_a_lane = st_n_idx[A_ROW_SH-1:0];
    wire                eng_a_we   = (state == S_STORE) && f_act_wb && st_valid;
    wire [DW-1:0]       eng_a_q    = requant(acc_flat[st_r*ACC_W +: ACC_W], f_shift, f_relu);

    always @(posedge clk) begin
        if (eng_a_we)
            amem[eng_a_addr][eng_a_lane*DW +: DW] <= eng_a_q;
        a_row <= amem[eng_a_addr];
    end

    // WEIGHT / BIAS engine read ports
    wire [W_ROW_AW-1:0] eng_w_addr = row_base + chunk[W_ROW_AW-1:0];  // wraps mod W_ROWS
    always @(posedge clk) begin
        w_row <= wmem[eng_w_addr];
        b_row <= bmem[tile[B_ROW_AW-1:0]];
    end

    // RESULT engine write port
    always @(posedge clk) begin
        if (res_we) rmem[res_idx] <= res_data;
    end

    // ── Everything else: registers, FIFO, FSM ─────────────────────────────
    wire push = wr_en && wr_is_regs && (wr_reg == REG_CTRL) && w_data_r[0];
    wire pop  = (state == S_IDLE) && !cq_empty;

    always @(posedge clk) begin
        if (rst) begin
            aw_valid_r <= 1'b0; w_valid_r <= 1'b0; bvalid_r <= 1'b0; bresp_r <= 2'b00;
            arready_r  <= 1'b0; rvalid_r  <= 1'b0; rdata_r <= {DATA_WIDTH{1'b0}};
            irq_en <= 1'b0; soft_reset <= 1'b0;
            cfg_k <= 0; cfg_n <= 0; cfg_wbase <= 0; cfg_flags <= 0;
        end else begin
            // ── write path ──
            if (s_axil_awvalid && s_axil_awready) begin
                aw_addr_r  <= s_axil_awaddr;
                aw_valid_r <= 1'b1;
            end
            if (s_axil_wvalid && s_axil_wready) begin
                w_data_r  <= s_axil_wdata;
                w_strb_r  <= s_axil_wstrb;
                w_valid_r <= 1'b1;
            end
            if (bvalid_r && s_axil_bready) bvalid_r <= 1'b0;

            soft_reset <= 1'b0;
            if (wr_en) begin
                aw_valid_r <= 1'b0;
                w_valid_r  <= 1'b0;
                bvalid_r   <= 1'b1;
                bresp_r    <= 2'b00;
                if (wr_is_regs) begin
                    case (wr_reg)
                        REG_CTRL: begin
                            if (w_data_r[1]) soft_reset <= 1'b1;
                            if (w_strb_r[0]) irq_en <= w_data_r[4];
                            if (w_data_r[0] && cq_full) bresp_r <= 2'b10; // dropped push
                        end
                        REG_STATUS: ;                                      // W1C handled below
                        REG_K:      cfg_k     <= w_data_r[K_W-1:0];
                        REG_N:      cfg_n     <= w_data_r[N_W-1:0];
                        REG_WBASE:  cfg_wbase <= w_data_r[W_ROW_AW-1:0];
                        REG_FLAGS:  cfg_flags <= w_data_r[FLAGS_W-1:0];
                        default:    bresp_r   <= 2'b10;                    // read-only / undefined
                    endcase
                end else if (wr_is_result || !(wr_is_weight || wr_is_act || wr_is_bias)) begin
                    bresp_r <= 2'b10;                                      // RESULT is read-only; holes are SLVERR
                end
            end

            // ── read path ──
            if (rvalid_r && s_axil_rready) rvalid_r <= 1'b0;
            arready_r <= 1'b0;
            if (rd_en) begin
                arready_r <= 1'b1;
                rvalid_r  <= 1'b1;
                if (s_axil_araddr[15]) begin
                    rdata_r <= wmem[rd_w_row][rd_w_lane*DATA_WIDTH +: DATA_WIDTH];
                end else begin
                    case (rd_region)
                        4'h0: case (rd_reg)
                            REG_CTRL:    rdata_r <= {27'b0, irq_en, 4'b0};
                            REG_STATUS:  rdata_r <= {15'b0, irq_o, state, 1'b0, cq_cnt, 2'b0,
                                                     cmd_dropped, ovf_sticky, cq_full, cq_empty, done,
                                                     (state != S_IDLE) || !cq_empty};
                            REG_K:       rdata_r <= {{(32-K_W){1'b0}}, cfg_k};
                            REG_N:       rdata_r <= {{(32-N_W){1'b0}}, cfg_n};
                            REG_WBASE:   rdata_r <= {{(32-W_ROW_AW){1'b0}}, cfg_wbase};
                            REG_FLAGS:   rdata_r <= {{(32-FLAGS_W){1'b0}}, cfg_flags};
                            REG_CYC_LO:  rdata_r <= cycle_cnt[31:0];
                            REG_CYC_HI:  rdata_r <= cycle_cnt[63:32];
                            REG_BUSYCYC: rdata_r <= busy_cnt;
                            REG_ID:      rdata_r <= {8'hAC, ROWS[7:0], COLS[7:0], 8'h01};
                            REG_CMDCNT:  rdata_r <= cmd_cnt;
                            default:     rdata_r <= 32'b0;
                        endcase
                        4'h1: rdata_r <= s_axil_araddr[11] ? 32'b0
                                       : amem[rd_a_row][rd_a_lane*DATA_WIDTH +: DATA_WIDTH];
                        4'h2: rdata_r <= rmem[rd_r_idx];
                        4'h3: rdata_r <= bmem[rd_b_row][rd_b_lane*DATA_WIDTH +: DATA_WIDTH];
                        default: rdata_r <= 32'b0;
                    endcase
                end
            end
        end
    end

    // Sticky status, counters, FIFO and engine — all under eng_rst so that
    // SOFT_RESET aborts a running command cleanly.
    integer q;
    always @(posedge clk) begin
        if (eng_rst) begin
            done <= 1'b0; ovf_sticky <= 1'b0; cmd_dropped <= 1'b0;
            cycle_cnt <= 64'd0; busy_cnt <= 32'd0; cmd_cnt <= 32'd0;
            cq_wr <= 0; cq_rd <= 0; cq_cnt <= 0;
            state <= S_IDLE;
            chunk <= 0; tile <= 0; row_base <= 0; n_base <= 0; st_r <= 0;
            chunks <= 1; tiles <= 1; last_mask <= {COLS{1'b1}};
            cur_k <= 0; cur_n <= 0; cur_wbase <= 0; cur_flags <= 0;
            p0_valid <= 1'b0; p0_last <= 1'b0; p0_mask <= {COLS{1'b0}};
            res_we <= 1'b0; res_idx <= 0; res_data <= 0;
        end else begin
            cycle_cnt <= cycle_cnt + 64'd1;
            if (state != S_IDLE) busy_cnt <= busy_cnt + 32'd1;
            if (arr_ovf) ovf_sticky <= 1'b1;

            // W1C bits of STATUS
            if (wr_en && wr_is_regs && (wr_reg == REG_STATUS)) begin
                if (w_data_r[1]) done        <= 1'b0;
                if (w_data_r[4]) ovf_sticky  <= 1'b0;
                if (w_data_r[5]) cmd_dropped <= 1'b0;
            end

            // ── command FIFO ──
            if (push) begin
                if (!cq_full) begin
                    cmdq[cq_wr] <= {cfg_flags, cfg_wbase, cfg_n, cfg_k};
                    cq_wr <= cq_wr + 1'b1;
                    done  <= 1'b0;
                end else begin
                    cmd_dropped <= 1'b1;
                end
            end
            if (pop) cq_rd <= cq_rd + 1'b1;
            case ({push && !cq_full, pop})
                2'b10:   cq_cnt <= cq_cnt + 1'b1;
                2'b01:   cq_cnt <= cq_cnt - 1'b1;
                default: ;
            endcase

            // ── engine FSM ──
            p0_valid <= 1'b0;
            p0_last  <= 1'b0;
            res_we   <= 1'b0;
            case (state)
                S_IDLE: begin
                    if (!cq_empty) begin
                        {cur_flags, cur_wbase, cur_n, cur_k} <= cq_head;
                        state <= S_LOAD;
                    end
                end

                S_LOAD: begin
                    // chunks = max(1, ceil(K/COLS)); tiles = max(1, ceil(N/ROWS))
                    chunks    <= (cur_k == 0) ? 1 : ((cur_k + COLS - 1) / COLS);
                    tiles     <= (cur_n == 0) ? 1 : ((cur_n + ROWS - 1) / ROWS);
                    last_mask <= (cur_k == 0)                 ? {COLS{1'b0}} :
                                 (cur_k[$clog2(COLS)-1:0] == 0) ? {COLS{1'b1}} :
                                 ~({COLS{1'b1}} << cur_k[$clog2(COLS)-1:0]);
                    tile      <= 0;
                    n_base    <= 0;
                    row_base  <= cur_wbase;
                    state     <= S_TILE_INIT;
                end

                S_TILE_INIT: begin
                    // b_row <= bmem[tile] happens in the engine-port block
                    chunk <= 0;
                    state <= S_TILE_INIT2;
                end

                S_TILE_INIT2: begin
                    // acc_load asserted (combinational from state)
                    state <= S_STREAM;
                end

                S_STREAM: begin
                    // w_row/a_row capture wmem[row_base+chunk] / amem[src,chunk]
                    // at this edge; tag them.
                    p0_valid <= 1'b1;
                    p0_last  <= (chunk == chunks - 1);
                    p0_mask  <= (chunk == chunks - 1) ? last_mask : {COLS{1'b1}};
                    chunk    <= chunk + 1'b1;
                    if (chunk == chunks - 1) state <= S_DRAIN;
                end

                S_DRAIN: begin
                    if (acc_done) begin
                        st_r  <= 0;
                        state <= S_STORE;
                    end
                end

                S_STORE: begin
                    res_we   <= st_valid;
                    res_idx  <= st_n[R_AW-1:0];
                    res_data <= acc_flat[st_r*ACC_W +: ACC_W];
                    st_r     <= st_r + 1'b1;
                    if (&st_r) state <= S_NEXT;   // st_r == ROWS-1 (ROWS is a power of two)
                end

                S_NEXT: begin
                    tile     <= tile + 1'b1;
                    n_base   <= n_base + ROWS;
                    row_base <= row_base + chunks[W_ROW_AW-1:0];
                    if (tile + 1 == tiles) begin
                        cmd_cnt <= cmd_cnt + 32'd1;
                        // A START pushed on this very cycle isn't in cq_cnt
                        // yet; without the second term this (later) assign
                        // would beat the push's `done <= 0` above and leave
                        // DONE=1 while the new command runs.
                        done    <= cq_empty && !(push && !cq_full);
                        state   <= S_IDLE;
                    end else begin
                        state   <= S_TILE_INIT;
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

    assign irq_o = done & irq_en;

endmodule
