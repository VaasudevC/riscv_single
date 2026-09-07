// Language: Verilog 2001
`timescale 1ns/1ps

/*
 * mac_array — ROWS×COLS output-stationary integer MAC array.
 *
 * Computes, for each row r, the running dot product
 *     acc[r] += sum_{c=0..COLS-1} w[r][c] * a[c]
 * once per cycle for as long as in_valid is held, i.e. one "chunk" of COLS
 * activations against a ROWS×COLS weight sub-block per cycle.  The weights
 * are *not* resident in the PEs (that is the systolic/weight-stationary
 * design, deferred) — the caller streams a fresh ROWS×COLS weight block
 * every cycle straight out of the weight SRAM.  What IS stationary here is
 * the accumulator: acc[r] stays put for the whole K-long dot product.
 *
 * Pipeline (3 register stages inside this module; the SRAM read register
 * feeding w_flat/a_flat in mac_accel.v is a 4th, upstream):
 *
 *   edge E1:  prod[r][c] <= w[r][c] * a[c]          (ROWS*COLS mac_pe's)
 *   edge E2:  rowsum[r]  <= tree(prod[r][0..COLS-1]) (balanced adder tree)
 *   edge E3:  acc[r]     <= acc[r] + rowsum[r]       (ACC_W-bit add)
 *
 * so in_valid presented at E0 (with the data) lands in acc after E3.
 * Throughput is one chunk per cycle; the critical path is the worst of
 * {one DW×DW multiplier, one $clog2(COLS)-deep tree of SUM_W-bit adders,
 * one ACC_W-bit adder} — none of these is wider than what the rest of the
 * SoC already has (the core's 32-bit ALU add), which is the whole point
 * of splitting the stages this way.
 *
 * Valid/last bits travel with the data (v1/v2, last1/last2) so the
 * upstream FSM never has to count pipeline depth; it just waits for
 * acc_done, which pulses exactly one cycle after the chunk tagged in_last
 * has been folded into acc.
 *
 * Overflow: ovf pulses on any cycle in which the E3 add wrapped in two's
 * complement (same sign in, different sign out).  MNIST can't actually
 * reach it (784 * 127 * 128 ≈ 12.7M ≪ 2^31), but a bias init near
 * INT32_MAX can, and the constrained-random test relies on this to hit
 * the overflow coverage bins.  It's a pulse — the wrapper makes it sticky.
 *
 * Flattened ports (Verilog-2001 has no array ports):
 *   w_flat        [(r*COLS + c)*DW +: DW]  = w[r][c]
 *   a_flat        [c*DW +: DW]             = a[c]
 *   acc_init_flat [r*ACC_W +: ACC_W]       = initial acc[r] (bias)
 *   acc_flat      [r*ACC_W +: ACC_W]       = acc[r]
 */
module mac_array #(
    parameter ROWS  = 8,
    parameter COLS  = 8,
    parameter DW    = 8,
    parameter ACC_W = 32
)(
    input  wire                       clk,
    input  wire                       rst,

    // Chunk input — one ROWS×COLS weight block + COLS activations
    input  wire                       in_valid,
    input  wire                       in_last,   // this chunk finishes the dot product
    input  wire [ROWS*COLS*DW-1:0]    w_flat,
    input  wire [COLS*DW-1:0]         a_flat,

    // Accumulator (re)initialisation — takes effect at the next edge.
    // Must not overlap with valid chunks still in flight for the same
    // accumulators (the FSM in mac_accel.v guarantees this by waiting for
    // acc_done before starting the next tile).
    input  wire                       acc_load,
    input  wire [ROWS*ACC_W-1:0]      acc_init_flat,

    output wire [ROWS*ACC_W-1:0]      acc_flat,
    output reg                        acc_done,  // 1-cycle pulse: acc holds the finished sum
    output reg                        ovf        // 1-cycle pulse: an E3 add wrapped
);
    // Width of an adder-tree node: a product is 2*DW bits, summing COLS of
    // them needs $clog2(COLS) more.
    localparam SUM_W = 2*DW + $clog2(COLS);

    // ── Stage 1: ROWS*COLS product registers ──────────────────────────────
    wire signed [2*DW-1:0] prod [0:ROWS*COLS-1];
    reg                    v1, last1;

    genvar r, c;
    generate
        for (r = 0; r < ROWS; r = r + 1) begin : g_row
            for (c = 0; c < COLS; c = c + 1) begin : g_col
                mac_pe #(.DW(DW)) pe (
                    .clk (clk),
                    .en  (1'b1),
                    .a   (a_flat[c*DW +: DW]),
                    .w   (w_flat[(r*COLS + c)*DW +: DW]),
                    .p   (prod[r*COLS + c])
                );
            end
        end
    endgenerate

    // ── Stage 2: per-row balanced adder tree, one packed vector per level ─
    // Level 0 holds the COLS sign-extended products, level L holds COLS>>L
    // partial sums, level LOG holds the row total.  Each level is its own
    // named vector (not one heap-indexed array) so that no signal depends
    // on itself — Verilator otherwise flags the whole array as a false
    // combinational loop (UNOPTFLAT).  Requires COLS to be a power of two.
    localparam LOG = $clog2(COLS);

    reg  signed [SUM_W-1:0] rowsum [0:ROWS-1];
    reg                     v2, last2;

    generate
        for (r = 0; r < ROWS; r = r + 1) begin : g_tree
            genvar lvl, i;
            for (lvl = 0; lvl <= LOG; lvl = lvl + 1) begin : g_lvl
                wire [SUM_W*(COLS>>lvl)-1:0] v;
                for (i = 0; i < (COLS>>lvl); i = i + 1) begin : g_n
                    if (lvl == 0) begin : g_leaf
                        assign v[i*SUM_W +: SUM_W] =
                            {{(SUM_W-2*DW){prod[r*COLS+i][2*DW-1]}}, prod[r*COLS+i]};
                    end else begin : g_sum
                        assign v[i*SUM_W +: SUM_W] =
                            $signed(g_lvl[lvl-1].v[(2*i)*SUM_W   +: SUM_W]) +
                            $signed(g_lvl[lvl-1].v[(2*i+1)*SUM_W +: SUM_W]);
                    end
                end
            end
            always @(posedge clk) rowsum[r] <= $signed(g_lvl[LOG].v[SUM_W-1:0]);
        end
    endgenerate

    // ── Stage 3: accumulators, one always block per row ──────────────────
    reg  signed [ACC_W-1:0] acc [0:ROWS-1];
    wire [ROWS-1:0]         ovf_vec;

    always @(posedge clk) begin
        if (rst) begin
            v1 <= 1'b0; last1 <= 1'b0;
            v2 <= 1'b0; last2 <= 1'b0;
            acc_done <= 1'b0;
            ovf      <= 1'b0;
        end else begin
            v1 <= in_valid;  last1 <= in_last;
            v2 <= v1;        last2 <= last1;
            acc_done <= v2 & last2;
            ovf      <= |ovf_vec;
        end
    end

    generate
        for (r = 0; r < ROWS; r = r + 1) begin : g_acc
            always @(posedge clk) begin
                if (rst)           acc[r] <= {ACC_W{1'b0}};
                else if (acc_load) acc[r] <= acc_init_flat[r*ACC_W +: ACC_W];
                else if (v2)       acc[r] <= acc_add(acc[r], rowsum[r]);
            end
            assign ovf_vec[r] = v2 & !acc_load & acc_ovf(acc[r], rowsum[r]);
        end
    endgenerate

    // Sign-extended accumulate and two's-complement overflow detect,
    // written as functions so the same expression is used for both.
    function signed [ACC_W-1:0] acc_add;
        input signed [ACC_W-1:0] x;
        input signed [SUM_W-1:0] y;
        begin
            acc_add = x + {{(ACC_W-SUM_W){y[SUM_W-1]}}, y};
        end
    endfunction

    function acc_ovf;
        input signed [ACC_W-1:0] x;
        input signed [SUM_W-1:0] y;
        reg   signed [ACC_W-1:0] ye, s;
        begin
            ye = {{(ACC_W-SUM_W){y[SUM_W-1]}}, y};
            s  = x + ye;
            acc_ovf = (x[ACC_W-1] == ye[ACC_W-1]) && (s[ACC_W-1] != x[ACC_W-1]);
        end
    endfunction

    generate
        for (r = 0; r < ROWS; r = r + 1) begin : g_out
            assign acc_flat[r*ACC_W +: ACC_W] = acc[r];
        end
    endgenerate
endmodule
