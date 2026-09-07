// Language: Verilog 2001
`timescale 1ns/1ps

/*
 * mac_pe — one processing element of the MAC array: a registered signed
 * DW×DW multiplier.  Deliberately *only* the multiplier (no local
 * accumulator): in the Phase-4 output-stationary array (mac_array.v) the
 * accumulation is done once per row after a balanced adder tree, so the
 * per-PE state is just the product register.  Keeping the PE this small
 * is what lets the same cell be reused unchanged as the inner multiplier
 * of a weight-stationary systolic PE later (where the accumulator and the
 * a/psum shift registers would be added around it, not inside it).
 *
 * `en` is the pipeline-advance strobe: when low the product register
 * holds, which is what a stalled/idle array wants (and is a free clock-
 * gating hook for synthesis).
 *
 * Timing: exactly one register stage — the product appears on `p` the
 * cycle after `a`/`w` are presented with en=1.
 */
module mac_pe #(
    parameter DW = 8
)(
    input  wire                   clk,
    input  wire                   en,
    input  wire signed [DW-1:0]   a,   // activation (int8)
    input  wire signed [DW-1:0]   w,   // weight     (int8)
    output reg  signed [2*DW-1:0] p    // product    (int16), registered
);
    always @(posedge clk) begin
        if (en) p <= a * w;
    end
endmodule
