// Language: SystemVerilog
`timescale 1ns/1ps

/*
 * fifo_v3 — minimal hand-written substitute for PULP common_cells'
 * fifo_v3.sv (not present in references/; dm_csrs.sv instantiates it,
 * unmodified, for its 2-deep DMI response queue). Implements only the
 * port subset dm_csrs.sv actually drives: clk_i/rst_ni/flush_i/testmode_i/
 * full_o/empty_o/usage_o/data_i/push_i/data_o/pop_i, with the same
 * `parameter type dtype` signature dm_csrs.sv's unmodified instantiation
 * expects (`.dtype(logic [$bits(dmi_resp_o)-1:0])`).
 *
 * "Show-ahead" read semantics: data_o presents the oldest queued entry
 * combinationally as soon as empty_o is low — dm_csrs.sv reads dmi_resp_o
 * (= this FIFO's data_o) without first asserting pop_i, so the value must
 * already be valid before pop_i fires.
 *
 * testmode_i is accepted but left unused (upstream routes it to BIST
 * logic, irrelevant for simulation).
 */
module fifo_v3 #(
    parameter type dtype = logic,
    parameter int  DEPTH = 8
) (
    input  logic                       clk_i,
    input  logic                       rst_ni,
    input  logic                       flush_i,
    input  logic                       testmode_i,
    output logic                       full_o,
    output logic                       empty_o,
    output logic [$clog2(DEPTH+1)-1:0] usage_o,
    input  dtype                       data_i,
    input  logic                       push_i,
    output dtype                       data_o,
    input  logic                       pop_i
);

  localparam int PtrWidth = (DEPTH > 1) ? $clog2(DEPTH) : 1;

  dtype                       mem_q [DEPTH];
  logic [PtrWidth-1:0]        wr_ptr_q, wr_ptr_d;
  logic [PtrWidth-1:0]        rd_ptr_q, rd_ptr_d;
  logic [$clog2(DEPTH+1)-1:0] cnt_q, cnt_d;

  logic push, pop;
  assign push = push_i && !full_o;
  assign pop  = pop_i  && !empty_o;

  assign full_o  = (cnt_q == DEPTH);
  assign empty_o = (cnt_q == 0);
  assign usage_o = cnt_q;
  assign data_o  = mem_q[rd_ptr_q];

  always_comb begin
    wr_ptr_d = wr_ptr_q;
    rd_ptr_d = rd_ptr_q;
    cnt_d    = cnt_q;
    if (push) wr_ptr_d = (wr_ptr_q == DEPTH-1) ? '0 : wr_ptr_q + 1'b1;
    if (pop)  rd_ptr_d = (rd_ptr_q == DEPTH-1) ? '0 : rd_ptr_q + 1'b1;
    if (push && !pop)      cnt_d = cnt_q + 1'b1;
    else if (pop && !push) cnt_d = cnt_q - 1'b1;
  end

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      wr_ptr_q <= '0;
      rd_ptr_q <= '0;
      cnt_q    <= '0;
    end else if (flush_i) begin
      wr_ptr_q <= '0;
      rd_ptr_q <= '0;
      cnt_q    <= '0;
    end else begin
      wr_ptr_q <= wr_ptr_d;
      rd_ptr_q <= rd_ptr_d;
      cnt_q    <= cnt_d;
      if (push) mem_q[wr_ptr_q] <= data_i;
    end
  end

endmodule : fifo_v3
