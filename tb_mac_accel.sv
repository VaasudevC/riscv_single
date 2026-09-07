// tb_mac_accel.sv — SystemVerilog verification environment for mac_accel.v.
//
// This is the same test plan as sim_mac_accel.cpp (which is what actually
// runs in this repo's CI, because Verilator 4.038 / Icarus 11 can't execute
// classes, constraints or covergroups) written the way a commercial
// simulator wants it:
//
//   axil_if        — AXI4-Lite interface + clocking block
//   axil_txn       — constrained-random transaction (address distribution
//                    weighted over the real address map, AW/W ordering,
//                    wait states, BREADY/RREADY backpressure)
//   axil_driver    — drives axil_txn's honouring its random timing
//   axil_monitor   — samples every handshake each cycle -> cg_axi_handshake
//   mac_cmd        — constrained-random command descriptor (K/N/flags edge
//                    bins, weight-SRAM wrap-around, in-place writeback)
//   scoreboard     — predicts with the *same* C++ model as the Verilator
//                    harness via DPI-C (mac_ref_dpi.cpp -> mac_ref.h), and
//                    checks every result write on the cycle it happens
//                    (index, value, cycle), BUSY_CYC, memory read-back,
//                    OVF / FIFO status.
//   covergroups    — cg_axi_handshake, cg_acc_overflow, cg_fifo (below).
//
// Run (examples):
//   vcs  -sverilog -timescale=1ns/1ps mac_pe.v mac_array.v mac_accel.v tb_mac_accel.sv mac_ref_dpi.cpp -CFLAGS "-I." && ./simv +seed=1 +iters=60
//   xrun -sv -timescale 1ns/1ps mac_pe.v mac_array.v mac_accel.v tb_mac_accel.sv mac_ref_dpi.cpp -cflags "-I."  +seed=1
// Front-end checked with slang (pyslang) — see README_p4.md.
`timescale 1ns/1ps

package mac_tb_pkg;
  // ── address map / register constants, mirrored from mac_accel.v ──
  localparam int ROWS = 8, COLS = 8, W_ROWS = 512, A_BYTES = 1024, N_MAX = 64, CMD_DEPTH = 4;
  localparam int REG_CTRL = 'h00, REG_STATUS = 'h04, REG_K = 'h08, REG_N = 'h0C, REG_WBASE = 'h10,
                 REG_FLAGS = 'h14, REG_CYC_LO = 'h18, REG_CYC_HI = 'h1C, REG_BUSYCYC = 'h20,
                 REG_ID = 'h24, REG_CMDCNT = 'h28;
  localparam int OFF_ACT0 = 'h1000, OFF_ACT1 = 'h1400, OFF_RESULT = 'h2000, OFF_BIAS = 'h3000, OFF_WEIGHT = 'h8000;
  localparam int ST_BUSY = 1, ST_DONE = 2, ST_FIFO_EMPTY = 4, ST_FIFO_FULL = 8, ST_OVF = 16, ST_CMD_DROPPED = 32;
  localparam int F_BIAS_EN = 1, F_RELU = 2, F_ACT_WB = 4, F_ACT_SRC = 8, F_ACT_DST = 16;
  localparam int ID_VALUE = 'hAC08_0801;

  // ── reference model, shared with the Verilator harness ──
  import "DPI-C" function int  mac_ref_write(input int offset, input int data, input int strb);
  import "DPI-C" function int  mac_ref_read(input int offset);
  import "DPI-C" function int  mac_ref_run(input int k, input int n, input int wbase, input int flags);
  import "DPI-C" function int  mac_ref_num_writes();
  import "DPI-C" function int  mac_ref_write_idx(input int i);
  import "DPI-C" function int  mac_ref_write_val(input int i);
  import "DPI-C" function int  mac_ref_write_tile(input int i);
  import "DPI-C" function int  mac_ref_write_row(input int i);
  import "DPI-C" function int  mac_ref_ovf();
  import "DPI-C" function int  mac_ref_chunks();
  import "DPI-C" function int  mac_ref_busy_cycles(input int k, input int n, input int wbase, input int flags);
  import "DPI-C" function void mac_ref_reset();

  // ── one AXI4-Lite transaction with its own random timing ──
  class axil_txn;
    rand bit        is_write;
    rand bit [15:0] addr;
    rand bit [31:0] data;
    rand bit [3:0]  strb;
    rand int unsigned aw_delay, w_delay, ar_delay;   // cycles before VALID is raised
    rand int unsigned ready_pct;                     // BREADY/RREADY duty
    bit [1:0]       resp;                            // captured
    bit [31:0]      rdata;                           // captured
    bit             aw_first, w_first, same_cycle;   // observed ordering

    constraint c_align  { addr[1:0] == 0; }
    constraint c_delays { aw_delay inside {[0:3]}; w_delay inside {[0:3]}; ar_delay inside {[0:3]};
                          ready_pct inside {[40:100]}; }
    constraint c_strb   { strb dist { 4'hF := 6, [4'h1:4'hE] := 4 }; }
    // weight the address space so every region and every register gets hit
    constraint c_addr   { addr dist { [16'h0000:16'h002C] := 30,        // registers
                                      [16'h0030:16'h0FFC] := 1,         // undefined regs (SLVERR)
                                      [16'h1000:16'h17FC] := 15,        // ACT0/ACT1
                                      [16'h1800:16'h1FFC] := 1,         // above ACT1 (SLVERR on write)
                                      [16'h2000:16'h20FC] := 8,         // RESULT (read-only)
                                      [16'h3000:16'h30FC] := 8,         // BIAS
                                      [16'h4000:16'h7FFC] := 1,         // hole
                                      [16'h8000:16'hFFFC] := 36 }; }    // WEIGHT
  endclass

  // ── command descriptor ──
  class mac_cmd;
    rand int unsigned k, n, wbase, shift;
    rand bit bias_en, relu, act_wb, act_src, act_dst;
    constraint c_k     { k dist { 0 := 1, [1:7] := 2, [8:64] := 4, [65:1023] := 3, 1024 := 1 }; }
    constraint c_n     { n dist { 0 := 1, [1:7] := 2, 8 := 2, [9:63] := 4, 64 := 2 }; }
    constraint c_wbase { wbase inside {[0:W_ROWS-1]}; wbase dist { [W_ROWS-40:W_ROWS-1] := 15, [0:W_ROWS-41] := 85 }; }
    constraint c_shift { shift dist { 0 := 3, [1:15] := 4, [16:31] := 3 }; }
    constraint c_flags { bias_en dist { 1 := 7, 0 := 3 }; act_wb dist { 1 := 6, 0 := 4 }; }
    function int unsigned flags();
      return (bias_en ? F_BIAS_EN : 0) | (relu ? F_RELU : 0) | (act_wb ? F_ACT_WB : 0)
           | (act_src ? F_ACT_SRC : 0) | (act_dst ? F_ACT_DST : 0) | (shift << 8);
    endfunction
    function int unsigned chunks(); return k == 0 ? 1 : (k + COLS - 1) / COLS; endfunction
    function int unsigned tiles();  return n == 0 ? 1 : (n + ROWS - 1) / ROWS; endfunction
    function bit wraps(); return (wbase + tiles() * chunks()) > W_ROWS; endfunction
  endclass
endpackage

// ── AXI4-Lite interface ──
interface axil_if (input logic clk);
  logic [15:0] awaddr;  logic [2:0] awprot; logic awvalid, awready;
  logic [31:0] wdata;   logic [3:0] wstrb;  logic wvalid,  wready;
  logic [1:0]  bresp;   logic bvalid, bready;
  logic [15:0] araddr;  logic [2:0] arprot; logic arvalid, arready;
  logic [31:0] rdata;   logic [1:0] rresp;  logic rvalid,  rready;
  clocking cb @(posedge clk);
    default input #1step output #1;
    output awaddr, awprot, awvalid, wdata, wstrb, wvalid, bready, araddr, arprot, arvalid, rready;
    input  awready, wready, bresp, bvalid, arready, rdata, rresp, rvalid;
  endclocking
  modport tb (clocking cb);
endinterface

module tb_mac_accel;
  import mac_tb_pkg::*;

  logic clk = 0, rst = 1;
  always #5 clk = ~clk;
  axil_if axi (clk);
  wire irq_o;

  mac_accel #(.ROWS(ROWS), .COLS(COLS), .ADDR_WIDTH(16)) dut (
    .clk(clk), .rst(rst),
    .s_axil_awaddr(axi.awaddr), .s_axil_awprot(axi.awprot), .s_axil_awvalid(axi.awvalid), .s_axil_awready(axi.awready),
    .s_axil_wdata(axi.wdata),   .s_axil_wstrb(axi.wstrb),   .s_axil_wvalid(axi.wvalid),   .s_axil_wready(axi.wready),
    .s_axil_bresp(axi.bresp),   .s_axil_bvalid(axi.bvalid), .s_axil_bready(axi.bready),
    .s_axil_araddr(axi.araddr), .s_axil_arprot(axi.arprot), .s_axil_arvalid(axi.arvalid), .s_axil_arready(axi.arready),
    .s_axil_rdata(axi.rdata),   .s_axil_rresp(axi.rresp),   .s_axil_rvalid(axi.rvalid),   .s_axil_rready(axi.rready),
    .irq_o(irq_o));

  int unsigned cycle = 0;
  always @(posedge clk) cycle <= cycle + 1;
  int errors = 0;
  int unsigned seed = 1, iters = 60;

  // ═════════════════════════════ covergroups ═════════════════════════════
  // (1) AXI handshake states — sampled every cycle by the monitor
  bit aw_fire, w_fire, b_fire, ar_fire, r_fire;
  bit aw_pending_first, w_pending_first;        // which of AW/W fired first in the current write
  covergroup cg_axi_handshake @(posedge clk);
    option.per_instance = 1;
    cp_aw : coverpoint {axi.awvalid, axi.awready} { bins idle = {2'b00}; bins wait_state = {2'b10}; bins ready_no_valid = {2'b01}; bins fire = {2'b11}; }
    cp_w  : coverpoint {axi.wvalid,  axi.wready}  { bins idle = {2'b00}; bins wait_state = {2'b10}; bins ready_no_valid = {2'b01}; bins fire = {2'b11}; }
    cp_b  : coverpoint {axi.bvalid,  axi.bready}  { bins idle = {2'b00}; bins backpressure = {2'b10}; bins ready_no_valid = {2'b01}; bins fire = {2'b11}; }
    cp_ar : coverpoint {axi.arvalid, axi.arready} { bins idle = {2'b00}; bins wait_state = {2'b10}; bins ready_no_valid = {2'b01}; bins fire = {2'b11}; }
    cp_r  : coverpoint {axi.rvalid,  axi.rready}  { bins idle = {2'b00}; bins backpressure = {2'b10}; bins ready_no_valid = {2'b01}; bins fire = {2'b11}; }
    cp_order : coverpoint {aw_fire, w_fire} iff (aw_fire || w_fire) { bins aw_only = {2'b10}; bins w_only = {2'b01}; bins same_cycle = {2'b11}; }
    cp_bresp : coverpoint axi.bresp iff (b_fire) { bins okay = {2'b00}; bins slverr = {2'b10}; illegal_bins other = {2'b01, 2'b11}; }
    cp_rresp : coverpoint axi.rresp iff (r_fire) { bins okay = {2'b00}; }
    x_aw_w : cross cp_aw, cp_w;
  endgroup

  // (2) accumulator bounds / overflow — sampled on every result write
  covergroup cg_acc_overflow @(posedge clk iff dut.res_we);
    option.per_instance = 1;
    cp_val : coverpoint dut.res_data {
      bins int32_min      = {32'h8000_0000};
      bins neg_huge       = {[32'h8000_0001:32'hBFFF_FFFF]};   // [-2^31, -2^30)
      bins neg            = {[32'hC000_0000:32'hFFFF_FFFF]};   // [-2^30, 0)
      bins zero           = {32'h0};
      bins pos            = {[32'h0000_0001:32'h4000_0000]};   // (0, 2^30]
      bins pos_huge       = {[32'h4000_0001:32'h7FFF_FFFE]};   // (2^30, 2^31-1)
      bins int32_max      = {32'h7FFF_FFFF};
    }
    cp_ovf : coverpoint dut.ovf_sticky { bins clear = {0}; bins set = {1}; }
    cp_row : coverpoint dut.res_idx[2:0];                       // every physical accumulator row stores
    x_val_ovf : cross cp_val, cp_ovf;
  endgroup

  // (3) command FIFO full/empty edge cases — sampled every cycle
  bit fifo_push, fifo_pop;
  assign fifo_push = dut.push;
  assign fifo_pop  = dut.pop;
  covergroup cg_fifo @(posedge clk);
    option.per_instance = 1;
    cp_count : coverpoint dut.cq_cnt { bins empty = {0}; bins partial[] = {[1:CMD_DEPTH-1]}; bins full = {CMD_DEPTH}; }
    cp_push_full  : coverpoint {fifo_push, dut.cq_full}  { bins push_when_full = {2'b11}; bins push_ok = {2'b10}; }
    cp_pop_edge   : coverpoint {fifo_pop, dut.cq_cnt == 1} { bins pop_to_empty = {2'b11}; bins pop_deeper = {2'b10}; }
    cp_push_pop   : coverpoint {fifo_push && !dut.cq_full, fifo_pop} { bins simultaneous = {2'b11}; bins push_only = {2'b10}; bins pop_only = {2'b01}; }
    cp_dropped    : coverpoint dut.cmd_dropped { bins clear = {0}; bins set = {1}; }
    cp_soft_reset : coverpoint dut.soft_reset iff (dut.state != 0) { bins mid_command = {1}; }
    x_count_push  : cross cp_count, cp_push_full;
  endgroup

  cg_axi_handshake cov_axi = new();
  cg_acc_overflow  cov_acc = new();
  cg_fifo          cov_fifo = new();

  // ═════════════════════════════ monitor ═════════════════════════════
  // Per-cycle handshake sampling and the cycle-level result-write trace.
  typedef struct { int unsigned cyc; int idx; int val; } res_evt_t;
  res_evt_t res_events[$];
  int unsigned last_load_cyc;
  logic [3:0] prev_state;

  always @(posedge clk) begin
    aw_fire <= axi.awvalid && axi.awready;
    w_fire  <= axi.wvalid  && axi.wready;
    b_fire  <= axi.bvalid  && axi.bready;
    ar_fire <= axi.arvalid && axi.arready;
    r_fire  <= axi.rvalid  && axi.rready;
    if (dut.state == 4'd1 && prev_state != 4'd1) last_load_cyc <= cycle + 1;
    prev_state <= dut.state;
    if (dut.res_we) res_events.push_back('{cycle, int'(dut.res_idx), int'(dut.res_data)});
  end

  // ═════════════════════════════ driver ═════════════════════════════
  task automatic drive(axil_txn t);
    int unsigned aw_d = t.aw_delay, w_d = t.w_delay, ar_d = t.ar_delay;
    bit aw_done = 0, w_done = 0, ar_done = 0, first_seen = 0;
    if (t.is_write) begin
      forever begin
        axi.cb.awaddr  <= t.addr; axi.cb.awprot <= 0; axi.cb.awvalid <= (!aw_done && aw_d == 0);
        axi.cb.wdata   <= t.data; axi.cb.wstrb  <= t.strb; axi.cb.wvalid <= (!w_done && w_d == 0);
        axi.cb.bready  <= ($urandom_range(99) < t.ready_pct);
        @(axi.cb);
        if (axi.awvalid && axi.awready) begin aw_done = 1; if (!first_seen && !(axi.wvalid && axi.wready)) begin t.aw_first = 1; first_seen = 1; end end
        else if (aw_d > 0) aw_d--;
        if (axi.wvalid && axi.wready)   begin w_done = 1;  if (!first_seen && !(axi.awvalid && axi.awready)) begin t.w_first = 1; first_seen = 1; end end
        else if (w_d > 0) w_d--;
        if (axi.awvalid && axi.awready && axi.wvalid && axi.wready) t.same_cycle = 1;
        if (axi.bvalid && axi.bready) begin
          t.resp = axi.bresp;
          axi.cb.awvalid <= 0; axi.cb.wvalid <= 0; axi.cb.bready <= 0;
          if (mac_ref_write(int'(t.addr), int'(t.data), int'(t.strb)) != 0 && t.resp != 0)
            begin errors++; $error("write to memory 0x%04x got SLVERR", t.addr); end
          return;
        end
      end
    end else begin
      forever begin
        axi.cb.araddr <= t.addr; axi.cb.arprot <= 0; axi.cb.arvalid <= (!ar_done && ar_d == 0);
        axi.cb.rready <= ($urandom_range(99) < t.ready_pct);
        @(axi.cb);
        if (axi.arvalid && axi.arready) ar_done = 1; else if (ar_d > 0) ar_d--;
        if (axi.rvalid && axi.rready) begin
          t.rdata = axi.rdata;
          axi.cb.arvalid <= 0; axi.cb.rready <= 0;
          return;
        end
      end
    end
  endtask

  function automatic axil_txn mk(bit is_write, int addr, int data = 0, int strb = 4'hF);
    axil_txn t = new();
    if (!t.randomize() with { is_write == local::is_write; addr == local::addr[15:0]; data == local::data; strb == local::strb; })
      $fatal(1, "randomize failed");
    return t;
  endfunction

  task automatic write(int addr, int data, int strb = 4'hF, output bit [1:0] resp);
    axil_txn t = mk(1, addr, data, strb); drive(t); resp = t.resp;
  endtask
  task automatic read(int addr, output int data);
    axil_txn t = mk(0, addr); drive(t); data = int'(t.rdata);
  endtask
  task automatic write_(int addr, int data); bit [1:0] r; write(addr, data, 4'hF, r); endtask

  task automatic push_cmd(mac_cmd c);
    write_(REG_K, c.k); write_(REG_N, c.n); write_(REG_WBASE, c.wbase); write_(REG_FLAGS, c.flags()); write_(REG_CTRL, 1);
  endtask

  task automatic wait_done(int max_polls = 40000);
    int s;
    repeat (max_polls) begin
      read(REG_STATUS, s);
      if ((s & ST_DONE) && !(s & ST_BUSY)) return;
    end
    errors++; $error("DONE never seen");
  endtask

  // ═════════════════════════════ scoreboard ═════════════════════════════
  task automatic verify_region(int base, int nbytes, string what);
    int got, exp;
    for (int off = 0; off < nbytes; off += 4) begin
      read(base + off, got); exp = mac_ref_read(base + off);
      if (got !== exp) begin errors++; $error("%s[0x%04x] = 0x%08x, model 0x%08x", what, off, got, exp); return; end
    end
  endtask

  task automatic run_and_check(mac_cmd c, string tag);
    int busy0, busy1, st, nw, exp_busy;
    int unsigned exp_cyc;
    write_(REG_STATUS, ST_DONE | ST_OVF);
    read(REG_BUSYCYC, busy0);
    res_events.delete();
    exp_busy = mac_ref_run(c.k, c.n, c.wbase, c.flags());
    push_cmd(c);
    wait_done();
    read(REG_BUSYCYC, busy1);
    read(REG_STATUS, st);
    nw = mac_ref_num_writes();
    if (res_events.size() != nw) begin errors++; $error("%s: %0d result writes, model %0d", tag, res_events.size(), nw); end
    for (int i = 0; i < nw && i < res_events.size(); i++) begin
      // STORE row r of tile t is visible on res_we at
      //   load + 1(LOAD) + t*(chunks+ROWS+7) + 2(TILE_INIT*) + chunks + 4(DRAIN) + r + 1(reg)
      exp_cyc = last_load_cyc + 1 + mac_ref_write_tile(i) * (mac_ref_chunks() + ROWS + 7) + 2 + mac_ref_chunks() + 4 + mac_ref_write_row(i) + 1;
      if (res_events[i].idx != mac_ref_write_idx(i) || res_events[i].val != mac_ref_write_val(i)) begin
        errors++; $error("%s: write #%0d result[%0d]=%0d, model result[%0d]=%0d", tag, i, res_events[i].idx, res_events[i].val, mac_ref_write_idx(i), mac_ref_write_val(i)); break;
      end
      if (res_events[i].cyc != exp_cyc) begin
        errors++; $error("%s: write #%0d at cycle %0d, model %0d", tag, i, res_events[i].cyc, exp_cyc); break;
      end
    end
    if (busy1 - busy0 != exp_busy) begin errors++; $error("%s: BUSY_CYC %0d, model %0d", tag, busy1 - busy0, exp_busy); end
    verify_region(OFF_RESULT, 4 * N_MAX, "RESULT");
    verify_region(OFF_ACT0, 2 * A_BYTES, "ACT");
    if (((st & ST_OVF) != 0) != (mac_ref_ovf() != 0)) begin errors++; $error("%s: OVF=%0d model %0d", tag, (st & ST_OVF) != 0, mac_ref_ovf()); end
    if ((st & ST_BUSY) || !(st & ST_DONE) || !(st & ST_FIFO_EMPTY)) begin errors++; $error("%s: final STATUS 0x%08x", tag, st); end
  endtask

  // ═════════════════════════════ tests ═════════════════════════════
  task automatic fill_region(int base, int nbytes, int mode);   // mode 0: 0x80, 1: 0x7F, else random
    bit [1:0] r;
    for (int off = 0; off < nbytes; off += 4) begin
      int d = mode == 0 ? 32'h8080_8080 : mode == 1 ? 32'h7F7F_7F7F : $urandom();
      write(base + off, d, $urandom_range(1, 15), r);
    end
  endtask

  initial begin
    int d; bit [1:0] r; int st, cnt; mac_cmd c; int drops, full_seen;
    if (!$value$plusargs("seed=%d", seed)) seed = 1;
    if (!$value$plusargs("iters=%d", iters)) iters = 60;
    void'($urandom(seed));
    mac_ref_reset();
    axi.cb.awvalid <= 0; axi.cb.wvalid <= 0; axi.cb.bready <= 0; axi.cb.arvalid <= 0; axi.cb.rready <= 0;
    repeat (3) @(posedge clk);
    rst = 0;
    repeat (2) @(posedge clk);

    $display("T1: registers");
    read(REG_ID, d);          if (d != ID_VALUE) begin errors++; $error("ID 0x%08x", d); end
    read(REG_STATUS, d);      if (d != ST_FIFO_EMPTY) begin errors++; $error("reset STATUS 0x%08x", d); end
    write_(REG_K, 'h7FF); read(REG_K, d);         if (d != 'h7FF) begin errors++; $error("CFG_K"); end
    write_(REG_FLAGS, 'h1F1F); read(REG_FLAGS, d); if (d != 'h1F1F) begin errors++; $error("CFG_FLAGS"); end
    write_(REG_CTRL, 'h10); read(REG_CTRL, d);    if (d != 'h10) begin errors++; $error("IRQ_EN"); end
    write_(REG_CTRL, 0);

    $display("T2: SLVERR");
    write(OFF_RESULT + 4, 1, 4'hF, r); if (r != 2) begin errors++; $error("RESULT write must SLVERR"); end
    write('h40, 1, 4'hF, r);           if (r != 2) begin errors++; $error("undefined reg must SLVERR"); end
    write('h4000, 1, 4'hF, r);         if (r != 2) begin errors++; $error("hole must SLVERR"); end
    write(REG_CYC_LO, 1, 4'hF, r);     if (r != 2) begin errors++; $error("CYCLE_LO write must SLVERR"); end

    $display("T3: memories with random strobes");
    fill_region(OFF_WEIGHT, W_ROWS * ROWS * COLS, 2);
    fill_region(OFF_ACT0, 2 * A_BYTES, 2);
    fill_region(OFF_BIAS, 4 * N_MAX, 2);
    verify_region(OFF_WEIGHT, 4096, "WEIGHT"); verify_region(OFF_ACT0, 2 * A_BYTES, "ACT"); verify_region(OFF_BIAS, 4 * N_MAX, "BIAS");

    $display("T4: %0d constrained-random commands", iters);
    for (int it = 0; it < iters; it++) begin
      automatic int mode = $urandom_range(3);
      automatic int wrow0 = $urandom_range(W_ROWS - 1), nrows = $urandom_range(1, 16);
      fill_region(OFF_WEIGHT + wrow0 * 64, ((wrow0 + nrows > W_ROWS ? W_ROWS - wrow0 : nrows)) * 64, mode);
      fill_region(OFF_ACT0 + $urandom_range(1) * A_BYTES + ($urandom_range(A_BYTES / 4 - 1) * 4) % (A_BYTES - 256), 256, mode);
      for (int i = 0; i < N_MAX; i++) begin
        automatic int bm = $urandom_range(9);
        automatic int b = bm == 0 ? 32'h7FFF_FFFF - $urandom_range(100000) : bm == 1 ? 32'h8000_0000 + $urandom_range(100000)
              : bm < 5 ? $urandom() : $urandom_range(2000) - 1000;
        write_(OFF_BIAS + 4 * i, b);
      end
      c = new();
      if (!c.randomize()) $fatal(1, "cmd randomize failed");
      run_and_check(c, $sformatf("T4.%0d", it));
      if (errors > 20) begin $display("too many errors"); break; end
    end

    $display("T5: command FIFO full / drop / count");
    write_(REG_CTRL, 2);   // SOFT_RESET
    repeat (2) @(posedge clk);
    c = new(); c.k = A_BYTES; c.n = N_MAX; c.wbase = 0; c.bias_en = 1; c.relu = 0; c.act_wb = 0; c.act_src = 0; c.act_dst = 0; c.shift = 0;
    drops = 0; full_seen = 0;
    read(REG_BUSYCYC, d);
    for (int i = 0; i < CMD_DEPTH + 2; i++) begin
      write_(REG_K, c.k); write_(REG_N, c.n); write_(REG_WBASE, c.wbase); write_(REG_FLAGS, c.flags());
      write(REG_CTRL, 1, 4'hF, r);
      read(REG_STATUS, st);
      if (st & ST_FIFO_FULL) full_seen = 1;
      if (r == 2) drops++; else void'(mac_ref_run(c.k, c.n, c.wbase, c.flags()));
    end
    if (drops < 1) begin errors++; $error("expected a dropped push"); end
    if (!full_seen) begin errors++; $error("FIFO_FULL never observed"); end
    read(REG_STATUS, st); if (!(st & ST_CMD_DROPPED)) begin errors++; $error("CMD_DROPPED not set"); end
    wait_done(400000);
    read(REG_CMDCNT, cnt); if (cnt != CMD_DEPTH + 2 - drops) begin errors++; $error("CMD_COUNT %0d", cnt); end
    read(REG_BUSYCYC, st); if (st - d != cnt * mac_ref_busy_cycles(c.k, c.n, c.wbase, c.flags())) begin errors++; $error("queued BUSY_CYC"); end
    verify_region(OFF_RESULT, 4 * N_MAX, "RESULT(after queue)");
    write_(REG_STATUS, ST_CMD_DROPPED);

    $display("T6: soft reset mid-command");
    push_cmd(c);
    repeat (50) @(posedge clk);
    read(REG_STATUS, st); if (!(st & ST_BUSY)) begin errors++; $error("should be busy"); end
    write_(REG_CTRL, 2);
    repeat (2) @(posedge clk);
    read(REG_STATUS, st); if ((st & ST_BUSY) || ((st >> 12) & 15) != 0 || !(st & ST_FIFO_EMPTY)) begin errors++; $error("after SOFT_RESET 0x%08x", st); end
    c = new(); c.k = 16; c.n = 8; c.wbase = 0; c.bias_en = 1; c.relu = 1; c.act_wb = 0; c.act_src = 0; c.act_dst = 0; c.shift = 0;
    run_and_check(c, "T6.after");

    $display("T7: irq");
    write_(REG_CTRL, 'h10); if (irq_o !== 1) begin errors++; $error("irq_o should be 1"); end
    write_(REG_STATUS, ST_DONE); if (irq_o !== 0) begin errors++; $error("irq_o should be 0"); end

    $display("\n=== COVERAGE ===  axi %.1f%%  acc/overflow %.1f%%  fifo %.1f%%",
             cov_axi.get_inst_coverage(), cov_acc.get_inst_coverage(), cov_fifo.get_inst_coverage());
    $display("=== RESULT === %s (%0d errors, %0d cycles)", errors ? "FAIL" : "PASS", errors, cycle);
    $finish;
  end
endmodule
