# Phase 4 — AXI4-Lite MAC Accelerator for Quantised-MNIST Inference

Phase 4 adds a memory-mapped integer neural-network accelerator to the
Phase-3 SoC: an 8×8 output-stationary int8 multiply-accumulate array with
32-bit accumulators, its own weight/activation/bias/result SRAMs, a 4-deep
command FIFO and an engine FSM, all behind one AXI4-Lite slave port on a new
fourth Tier-1 crossbar master (`0x2000_0000`, 64 KB).  A bare-metal C driver
runs a real 784-32-10 MLP on a real MNIST digit through it, then runs the
same integer arithmetic in software on the RISC-V core, and the two results
— and the numpy reference that trained the weights — agree bit for bit.

Like the earlier READMEs, this one is written so the RTL could be redrawn
from it: every register bit, every address-decode expression, the FSM
transition table with exact cycle counts, the SRAM layout formulas, the
requantisation function, the verification checks and the benchmark numbers
are all transcribed from the source, not summarised.

Everything here was chosen by the four design decisions made at the start of
the phase (recorded in the architecture doc §7.1): **output-stationary MLP
array first** (not systolic), **Verilator C++ harness as the executable
verification + SystemVerilog covergroup bench shipped for a commercial
simulator** (Verilator 4.038 / Icarus 11 can't run classes or covergroups),
**new Tier-1 region via a 3×4 crossbar** (the 8 KB Tier-2 window can't hold
25 KB of weights), and **numpy-trained real MNIST weights** (not synthetic).

---

## What changed since Phase 3

| Area | Phase 3 | Phase 4 |
|---|---|---|
| Tier-1 crossbar | `axil_crossbar_wrap_3x3` (IMEM, DMEM, peripheral window) | `axil_crossbar_wrap_3x4` — same three plus **m03 → `mac_accel`** at `0x2000_0000/64 KB` |
| Accelerator | none | `mac_pe.v` + `mac_array.v` + `mac_accel.v` (new) |
| Verification | Verilator C++ replicas of the Verilog testbenches | + `sim_mac_accel.cpp` (constrained-random AXI, scoreboard vs `mac_ref.h`, functional coverage), `sim_mac_soc.cpp` (full-SoC driver run vs golden), `tb_mac_accel.sv` + `mac_ref_dpi.cpp` (SV classes/constraints/covergroups, DPI to the same model) |
| Software | UART demo, interrupt test | `tests/mac_accel.h` (driver), `tests/mnist_accel.c` (orchestration + HW-vs-SW benchmark), `tests/mnist_weights.h` (generated int8 network), `tests/mac_types.h` |
| Tooling | — | `tools/train_mnist_int8.py` (numpy trainer/quantiser), `make mac-lint / mac-test-v / mac-soc-v / mnist-weights` |
| Core | unchanged | unchanged — but see "Findings": the core's M-extension decode lacks DIVU/REMU |

Nothing in the Phase-3 flows changed behaviour: `make axi-crossbar-v`,
`make axi-uart-v` and `make dtm-test` all still pass against the 3×4 system
(re-run as part of this phase).

---

## Architecture

```
┌──────────────────────────────────────────────────────────────────────────────┐
│                          riscv_axi_system.v                                  │
│  ┌─────────────┐   ┌──────────────────────────┐                              │
│  │ riscv_core  │s00│ Tier-1: axil_crossbar_    ├─m00─► IMEM  axil_ram 64 KB   │
│  │  IF ────────┼──►│ wrap_3x4                  ├─m01─► DMEM  axil_ram 64 KB   │
│  │  MEM ───────┼s01│                           ├─m02─► Tier-2 (UART, PLIC)   │
│  │             │   │                           ├─m03─► mac_accel 64 KB       │
│  └─────────────┘   │  s02 = jtag_dtm SBA       │      0x2000_0000            │
│                    └──────────────────────────┘                              │
│                                                                              │
│  mac_accel.v (m03)                                                           │
│  ┌──────────────────────────────────────────────────────────────────────┐    │
│  │ AXI4-Lite slave ──► regs ──► CMD FIFO (4) ──► engine FSM              │    │
│  │      │                                          │                     │    │
│  │      ├─► WEIGHT SRAM 512×512b ──(row)──────────►│                     │    │
│  │      ├─► ACT SRAM 2×128×64b ───(row, masked)───►│  mac_array 8×8      │    │
│  │      ├─► BIAS SRAM 8×256b ─────(acc init)──────►│  E1 64× mac_pe      │    │
│  │      │                                          │  E2 8× adder tree   │    │
│  │      └─◄ RESULT 64×32b ◄──(STORE, 1/cycle)──────┤  E3 8× acc[31:0]    │    │
│  │            ACT SRAM ◄──(int8 writeback)─────────┘                     │    │
│  └──────────────────────────────────────────────────────────────────────┘    │
└──────────────────────────────────────────────────────────────────────────────┘
```

### Address map

| Region | Base | Size | Bus tier | Module |
|---|---|---|---|---|
| IMEM | `0x0000_0000` | 64 KB | Tier-1 m00 | `axil_ram` |
| DMEM | `0x0001_0000` | 64 KB | Tier-1 m01 | `axil_ram` |
| Peripheral window | `0x1000_0000` | 8 KB | Tier-1 m02 → Tier-2 | UART `+0x0`, PLIC `+0x1000` (unchanged, `README_p3.md`) |
| **MAC accelerator** | **`0x2000_0000`** | **64 KB** | **Tier-1 m03** | **`mac_accel.v`** |

`riscv_axi_system.v` passes only `m03_a{w,r}addr[15:0]` to `mac_accel`
(`ADDR_WIDTH=16`); the accelerator decodes the window on `addr[15:12]`.

---

## New files

| File | Role |
|---|---|
| `mac_pe.v` | One PE = one registered signed 8×8 multiplier, nothing else (so it can be reused as the inner multiplier of a systolic PE later) |
| `mac_array.v` | ROWS×COLS grid of `mac_pe` + per-row balanced adder trees + per-row 32-bit accumulators; 3 pipeline stages; overflow detect; `acc_done` pulse |
| `mac_accel.v` | AXI4-Lite wrapper: register file, four SRAMs with AXI + engine ports, command FIFO, engine FSM, cycle counters, IRQ |
| `axil_crossbar_wrap_3x4.v` | Tier-1 crossbar with a fourth master; generated from the 3×3 wrapper (M03 params/ports, `M_COUNT=4`) |
| `mac_ref.h` | Header-only bit-accurate C++ model of `mac_accel` (chunk-wise accumulate, tile-ordered writeback, cycle formula) |
| `sim_mac_accel.cpp` | Standalone constrained-random AXI harness + scoreboard + coverage (the executable verification) |
| `sim_mac_soc.cpp` | Full-SoC run of the driver; checks UART output vs `tests/mnist_golden.txt` |
| `tb_mac_accel.sv` | SystemVerilog bench: `axil_if`, `axil_txn`/`mac_cmd` constrained-random classes, driver/monitor, DPI scoreboard, three covergroups |
| `mac_ref_dpi.cpp` | `extern "C"` DPI shim around `mac_ref.h` for the SV bench |
| `tests/mac_accel.h` | Driver: register/memory macros, weight tiling, load/run/wait helpers |
| `tests/mnist_accel.c` | Orchestration + benchmark program (HW path, SW path, UART report) |
| `tests/mac_types.h` | `<stdint.h>` shim — the toolchain has no newlib (see Findings) |
| `tests/mnist_weights.h`, `tests/mnist_golden.txt` | Generated: int8 weights/bias, shift, test image, expected logits |
| `tools/train_mnist_int8.py` | numpy-only trainer + post-training quantiser that generates the two files above |

---

## `mac_pe.v` and `mac_array.v` — the datapath

### PE

```verilog
always @(posedge clk) if (en) p <= a * w;   // signed DW×DW → 2*DW, one register
```
`en` is tied to 1 in this phase (the array never stalls; the FSM simply
stops presenting `in_valid`).

### Array: what "output-stationary" means here

For each of the ROWS=8 rows `r`, once per cycle while `in_valid=1`:

```
acc[r] += Σ_{c=0..7} w[r][c] · a[c]
```

The **weights are not resident** in the PEs — a fresh 8×8 int8 block
(512 bits) is streamed from the weight SRAM every cycle, together with 8
activations broadcast down the columns.  What stays put is the accumulator:
`acc[r]` holds the running dot product of output neuron `r` for the whole
K-long input.  (The weight-stationary systolic alternative was deliberately
deferred — architecture doc §7.1.)

### Pipeline (register stages, edge by edge)

| Edge | Stage | What is registered | Width |
|---|---|---|---|
| E0 | (in `mac_accel`) SRAM read | `w_row` (512 b), `a_row` (64 b), `p0_valid/last/mask` | — |
| E1 | 64 × `mac_pe` | `prod[r*8+c] = w[r][c] * a[c]` | 16 b signed |
| E2 | 8 × adder tree | `rowsum[r]` | `SUM_W = 2*DW + $clog2(COLS)` = 19 b |
| E3 | 8 × accumulator | `acc[r] = acc[r] + sext(rowsum[r])` | 32 b |

`v1/last1` and `v2/last2` shadow the data through E1/E2, and
`acc_done <= v2 & last2` pulses one cycle after the chunk tagged `in_last`
has been folded in.  Total latency in_valid→acc = 3 cycles inside the array,
4 counting the SRAM register upstream; throughput one chunk per cycle.  The
critical path is the worst of one 8×8 multiplier, one 3-deep tree of 19-bit
adders, or one 32-bit adder — none wider than the core's own 32-bit ALU add.

### Adder tree — one packed vector per level

```verilog
for (lvl = 0; lvl <= LOG; lvl = lvl + 1) begin : g_lvl
    wire [SUM_W*(COLS>>lvl)-1:0] v;
    for (i = 0; i < (COLS>>lvl); i = i + 1) begin : g_n
        if (lvl == 0) assign v[i*SUM_W +: SUM_W] = sext(prod[r*COLS+i]);
        else          assign v[i*SUM_W +: SUM_W] = $signed(g_lvl[lvl-1].v[(2*i)*SUM_W +: SUM_W])
                                                 + $signed(g_lvl[lvl-1].v[(2*i+1)*SUM_W +: SUM_W]);
    end
end
always @(posedge clk) rowsum[r] <= $signed(g_lvl[LOG].v[SUM_W-1:0]);
```
The first version used a single heap-indexed `wire node[0:2*COLS-2]`
array; Verilator 4.038 flags any array whose elements depend on other
elements of the same array as a combinational loop (`UNOPTFLAT`), so the
tree is written level-by-level with a distinct named vector per level.
Requires COLS to be a power of two.

### Accumulate and overflow detect

```verilog
acc_add = x + {{(ACC_W-SUM_W){y[SUM_W-1]}}, y};                       // sign-extend, wrap
acc_ovf = (x[ACC_W-1] == ye[ACC_W-1]) && (s[ACC_W-1] != x[ACC_W-1]);   // same sign in, different out
assign ovf_vec[r] = v2 & !acc_load & acc_ovf(acc[r], rowsum[r]);
ovf <= |ovf_vec;                                                        // 1-cycle pulse
```
Overflow is checked on the **chunk-level** 32-bit add (acc + rowsum), not
per product — the reference model does exactly the same.  MNIST cannot
reach it (|acc| ≤ 784·127·128 ≈ 12.7 M ≪ 2³¹); the random test forces it
through bias values near INT32_MAX/MIN.

`acc_load` (from `mac_accel`'s TILE_INIT2 state) loads `acc_init_flat`
(bias or zero) and takes priority over accumulation; the FSM guarantees no
chunk is in flight when it's asserted.

---

## `mac_accel.v` — the wrapper

### Parameters (as instantiated in `riscv_axi_system.v`)

`ROWS=8 COLS=8 DW=8 ACC_W=32 ADDR_WIDTH=16 DATA_WIDTH=32 W_ROWS=512 A_BYTES=1024 N_MAX=64 CMD_DEPTH=4`

Derived: `W_ROW_BYTES=64 W_ROW_SH=6 W_ROW_AW=9 W_LANE_AW=4 · A_ROW_BYTES=8 A_ROW_SH=3 A_ROWS_BUF=128 A_BUF_AW=7 A_ROW_AW=8 A_BUF_SH=10 A_LANE_AW=1 · B_ROW_BYTES=32 B_ROW_SH=5 B_ROWS=8 B_ROW_AW=3 B_LANE_AW=3 · R_AW=6 K_W=11 N_W=7 CMD_W=40`.

### Window decode (`addr[15:12]`, then finer)

| `addr[15:12]` | Region | Row / index extraction | Write | Read |
|---|---|---|---|---|
| `1xxx` (addr[15]=1) | WEIGHT, 32 KB | row `addr[14:6]`, word lane `addr[5:2]` | byte-strobed into `wmem[row][lane*32+8i +: 8]` | `wmem[row][lane*32 +: 32]` |
| `0000` | registers | word `addr[7:2]` (table below) | per register | per register |
| `0001` | ACT0/ACT1, 2 KB (`addr[11]` must be 0) | row `addr[10:3]` (bit 10 = buffer), lane `addr[2]` | byte-strobed | word; `addr[11]=1` reads 0 |
| `0010` | RESULT, 256 B | index `addr[7:2]` | **SLVERR** (read-only) | `rmem[idx]` |
| `0011` | BIAS, 256 B | row `addr[7:5]`, lane `addr[4:2]` | byte-strobed | word |
| `0100`–`0111` | hole | — | SLVERR | 0 |

Only the bits listed are decoded — e.g. RESULT aliases every 256 B across
its 4 KB, WEIGHT rows are indexed by `addr[14:6]` only.  Reads always
return `RRESP=OKAY`; writes return `BRESP=SLVERR (2'b10)` for RESULT,
holes, read-only/undefined registers, and a START pushed into a full FIFO.

### Register file (`addr[7:2]`; byte offsets)

| Offset | Name | Bits (exact, from the RTL) |
|---|---|---|
| `0x00` | CTRL | W: `[0]` START (W1P: push `{cfg_flags, cfg_wbase, cfg_n, cfg_k}` into the FIFO), `[1]` SOFT_RESET (W1P), `[4]` IRQ_EN (RW, only when `wstrb[0]`). R: `{27'b0, irq_en, 4'b0}` |
| `0x04` | STATUS | R: `{15'b0, irq_o, state[3:0], 1'b0, cq_cnt[2:0], 2'b0, cmd_dropped, ovf_sticky, cq_full, cq_empty, done, busy}` → `[0]` BUSY `= (state!=IDLE) \|\| !cq_empty`, `[1]` DONE, `[2]` FIFO_EMPTY, `[3]` FIFO_FULL, `[4]` OVF, `[5]` CMD_DROPPED, `[10:8]` FIFO_COUNT, `[15:12]` STATE, `[16]` IRQ. W: writing 1 to bit 1/4/5 clears DONE/OVF/CMD_DROPPED (W1C); other bits ignored |
| `0x08` | CFG_K | RW `[10:0]` (values > 1024 are accepted but index the ACT buffer modulo its size — don't) |
| `0x0C` | CFG_N | RW `[6:0]` |
| `0x10` | CFG_WBASE | RW `[8:0]` weight-SRAM row |
| `0x14` | CFG_FLAGS | RW `[0]` BIAS_EN `[1]` RELU `[2]` ACT_WB `[3]` ACT_SRC `[4]` ACT_DST `[12:8]` SHIFT |
| `0x18` | CYCLE_LO | R `cycle_cnt[31:0]` — free-running, cleared by reset/SOFT_RESET |
| `0x1C` | CYCLE_HI | R `cycle_cnt[63:32]` |
| `0x20` | BUSY_CYC | R cycles with `state != IDLE` since reset/SOFT_RESET |
| `0x24` | ID | R `{8'hAC, ROWS[7:0], COLS[7:0], 8'h01}` = `0xAC08_0801` |
| `0x28` | CMD_COUNT | R commands retired since reset/SOFT_RESET |
| other | — | R 0, W SLVERR |

CFG_* are **sampled at the START write** (they ride in the FIFO entry), so
software may reprogram them for the next layer while the current one runs.

### DONE semantics (and the race that review caught)

`done` is set when the engine leaves NEXT for IDLE with the FIFO empty;
cleared by a successful push or by W1C:

```verilog
if (push && !cq_full) begin ... done <= 1'b0; end                 // earlier in the block
...
S_NEXT: if (tile + 1 == tiles) begin
    done  <= cq_empty && !(push && !cq_full);                     // later in the block
    state <= S_IDLE;
```
The second term was added during this phase's RTL review: a START landing
on the very cycle the last tile finishes is not yet counted in `cq_cnt`, so
the plain `done <= cq_empty` (being the later non-blocking assignment)
would have beaten the push's clear and left DONE=1 while the new command
executed.  No test had hit it — the driver always W1Cs DONE before pushing
and the harness's `wait_done` polls `DONE && !BUSY` — so it's a review find,
not a test find.  `irq_o = done & irq_en`.

### Command FIFO

4 × 40-bit entries `{flags[12:0], wbase[8:0], n[6:0], k[10:0]}`, 2-bit
pointers, 3-bit count.  `push = wr_en && wr_is_regs && wr_reg==CTRL && wdata[0]`;
`pop = (state==IDLE) && !cq_empty`.  Push into a full FIFO: entry
discarded, `cmd_dropped <= 1`, that write's BRESP = SLVERR.  Simultaneous
push+pop leaves the count unchanged.  SOFT_RESET flushes it.

### SRAMs and their ports

| SRAM | Geometry | AXI port | Engine port |
|---|---|---|---|
| `wmem` | 512 × 512 b (32 KB) | 32-bit byte-strobed R/W | read-only, 512 b (`w_row <= wmem[row_base + chunk[8:0]]`, wraps mod 512) |
| `amem` | 256 × 64 b (2 × 1 KB) | 32-bit byte-strobed R/W | **one** read-first R/W port: address `{act_src, chunk[6:0]}` in STREAM, `{act_dst, st_n[9:3]}` otherwise; byte write `eng_a_lane = st_n[2:0]` in STORE only |
| `bmem` | 8 × 256 b | 32-bit byte-strobed R/W | read-only, 256 b (`b_row <= bmem[tile[2:0]]`) |
| `rmem` | 64 × 32 b | read-only | write-only (`res_we/res_idx/res_data`) |

No arbitration between the two ports — software must not write
WEIGHT/ACT/BIAS while BUSY.  The AXI-vs-engine width mismatch on `wmem`
(32 b vs 512 b) is an asymmetric-port BRAM in FPGA terms.

### Weight SRAM layout the engine expects

For a layer with `CH = ceil(K/8)` chunks starting at row `WBASE`:

```
row(t, c)                 = WBASE + t·CH + c            (mod 512)
byte (r·8 + col) of row   = W[t·8 + r][c·8 + col]        (t = tile, r = row in tile)
32-bit word h of a row    = bytes 4h..4h+3  →  r = h>>1, cols (h&1)·4 .. +3
```
Rows for outputs ≥ N in the last tile are read but their results discarded.
A layer occupies `ceil(N/8)·CH` rows: layer 1 of the demo (K=784, N=32) is
4 × 98 = 392 rows, layer 2 (K=32, N=10) is 2 × 4 = 8 rows at WBASE=392.
The driver's `mac_load_weights()` implements exactly this mapping from a
natural `W[N][K]` array.

### Engine FSM — transition table with cycle counts

| # | State | Does | Next | Cycles |
|---|---|---|---|---|
| 0 | IDLE | if `!cq_empty`: latch `{cur_flags,cur_wbase,cur_n,cur_k} <= cq_head`, pop | LOAD | (not counted in BUSY_CYC) |
| 1 | LOAD | `chunks = K==0 ? 1 : ceil(K/8)`; `tiles = N==0 ? 1 : ceil(N/8)`; `last_mask = K==0 ? 0 : K%8==0 ? 8'hFF : ~(8'hFF << K%8)`; `tile=0, n_base=0, row_base=WBASE` | TILE_INIT | 1 |
| 2 | TILE_INIT | `b_row <= bmem[tile]` (engine port); `chunk=0` | TILE_INIT2 | 1 |
| 3 | TILE_INIT2 | `acc_load=1` → `acc[r] = BIAS_EN ? b_row[r] : 0` | STREAM | 1 |
| 4 | STREAM | each cycle: capture `wmem[row_base+chunk]`, `amem[{src,chunk}]`; `p0_valid=1`, `p0_last=(chunk==chunks-1)`, `p0_mask = last ? last_mask : 8'hFF`; `chunk++` | DRAIN when `chunk==chunks-1` | `chunks` |
| 5 | DRAIN | wait for `acc_done` (E1, E2, E3, +1 for the `acc_done` register) | STORE (`st_r=0`) | 4 |
| 6 | STORE | `st_n = n_base + st_r`; if `st_n < N`: `res_we=1, res_idx=st_n, res_data=acc[st_r]`; if also ACT_WB: `amem[{dst, st_n[9:3]}][st_n[2:0]*8 +: 8] <= requant(acc[st_r])`; `st_r++` | NEXT when `&st_r` | 8 (= ROWS) |
| 7 | NEXT | `tile++`, `n_base += 8`, `row_base += chunks`; if last tile: `cmd_cnt++`, `done <= …` | IDLE or TILE_INIT | 1 |

So **BUSY_CYC per command = 1 + tiles × (chunks + 15)** (= 1 + tiles·(2+chunks+4+8+1)).
Demo: layer 1 = 1 + 4·(98+15) = 453; layer 2 = 1 + 2·(4+15) = 39; total
492 — which is exactly what the driver read back from BUSY_CYC.

Result write `(tile t, row r)` appears on `res_we` at cycle
`load + 1 + t·(chunks+15) + 2 + chunks + 4 + r + 1` relative to the cycle
`state` became LOAD; both harnesses assert this for every write.

### Requantisation (ACT_WB path)

```verilog
function [7:0] requant(input signed [31:0] acc, input [4:0] sh, input relu);
    s = acc >>> sh;                       // arithmetic shift, no rounding
    if (relu && s < 0) s = 0;
    requant = (s > 127) ? 8'h7F : (s < -128) ? 8'h80 : s[7:0];
```
Written as one byte into ACT[DST] at index `n` (the output-neuron index),
**tile by tile** — tile 0's eight bytes land before tile 1 starts reading.
Consequence: with ACT_DST == ACT_SRC and K > 8, later tiles read
already-overwritten inputs.  That's legal, deterministic, modelled and
covered (`flag.act_wb.in_place`); a sane driver ping-pongs (layer 1: ACT0 →
ACT1, layer 2 reads ACT1).

### AXI4-Lite slave behaviour

Same scheme as `plic.v`: AW and W are latched independently
(`awready = !aw_valid_r`, `wready = !w_valid_r`), the write executes on
`wr_en = aw_valid_r && w_valid_r && (!bvalid_r || bready)`, one outstanding
write.  Reads: `rd_en = arvalid && !arready_r && (!rvalid_r || rready)`;
`arready` is a one-cycle pulse and `rdata/rvalid` are valid the cycle after
`rd_en` — a 1-cycle read latency for every region including the wide SRAMs.

### Reset domains

`rst` (= `sys_reset` = `reset | ndmreset`) resets the AXI channel state,
CFG_* and IRQ_EN.  `eng_rst = rst | soft_reset` additionally resets the
FIFO, engine, sticky status, counters and `mac_array`.  **No reset touches
the SRAMs** — like IMEM/DMEM, weights survive a debugger `reset halt`.

---

## `axil_crossbar_wrap_3x4.v`

Generated from `axil_crossbar_wrap_3x3.v` by a script that duplicated the
`M02_*` parameter blocks and `m02_axil_*` ports as `M03_*`/`m03_axil_*`,
set `M_COUNT = 4`, and prepended the M03/m03 element to every
concatenation (`{ w_a_r(M03_BASE_ADDR), w_a_r(M02_BASE_ADDR), … }` etc.).
`M0x_CONNECT_READ/WRITE` stay 3 bits (one per slave port: IF, MEM, SBA).
Instantiated with `M03_BASE_ADDR=32'h2000_0000, M03_ADDR_WIDTH=32'd16`.

---

## Verification

### Reference model — `mac_ref.h`

Header-only, compiled into both C++ harnesses and the DPI shim.  Beyond the
arithmetic, it reproduces the RTL's observable order: chunk-wise
accumulation with overflow checked on the 32-bit chunk add, tile-ordered
result writes (`Trace::writes` in emission order, with tile/row for the
cycle formula), ACT writeback applied after each tile (so in-place
overwrite is modelled), K=0 as one fully-masked chunk, N=0 as no writes,
row wrap modulo 512, and `busy_cycles()` = the FSM formula above.

### Executable environment — `sim_mac_accel.cpp` (`make mac-test-v`)

DUT = `mac_accel` alone; the harness is the AXI master.

* **Constrained-random AXI BFM** — for every transaction: AW delay 0–3, W
  delay 0–3 (so AW-first, W-first and same-cycle all occur), AR delay 0–3,
  BREADY/RREADY asserted with 70 % probability per cycle.  Handshake
  states are sampled every cycle before the clock edge.
* **Monitor** — samples `state`, `res_we/res_idx/res_data`, `cq_cnt` every
  tick; timestamps each result write; records the cycle `state` became LOAD.
* **Scoreboard, per command** — (1) each DUT result write == model's next
  write in **index, value and cycle** (formula above); (2) `BUSY_CYC` delta
  == `busy_cycles()`; (3) RESULT and both ACT buffers read back over AXI
  == model; (4) STATUS.OVF == model, final STATUS == `DONE|FIFO_EMPTY`,
  not BUSY.
* **Tests** — T1 reset/ID/RW; T2 SLVERR on RESULT, undefined register,
  hole, read-only register, above-ACT1; T3 all three memories written with
  random byte strobes and read back; T4 directed 8-term dot product checked
  by hand; T5 N constrained-random commands (K/N/WBASE/flags distributions
  weighted to the edge bins, memories re-randomised each iteration with
  all-0x80 / all-0x7F / random modes, bias near INT32 limits 20 % of the
  time); T6 six pushes of a ~1200-cycle command into the 4-deep FIFO →
  FIFO_FULL observed, ≥1 SLVERR drop, CMD_DROPPED, CMD_COUNT and queued
  BUSY_CYC exact, memories correct; T7 SOFT_RESET mid-command then a clean
  command; T8 `irq_o` follows DONE&IRQ_EN.
* **Functional coverage** (mirrors the SV covergroups), printed at the end.

Results: seed 1 / 60 iterations — `PASS (0 failures, 296,949 cycles)`;
seed 7 / 150 iterations — `PASS (0 failures, 643,250 cycles)`.  Every
listed bin was hit in both runs, including `acc.overflow` (29 / 68 hits),
`acc.[-2^31,-2^30)` and `acc.(2^30,2^31)`, `fifo.became_full`,
`fifo.push_when_full`, `k.zero`/`k.max`, `n.zero`/`n.max`, `wbase.wraps`,
`flag.act_wb.in_place`, all three AW/W orderings and all four backpressure
bins.  Both runs were repeated after the DONE-race fix with identical results.

### SystemVerilog environment — `tb_mac_accel.sv` + `mac_ref_dpi.cpp`

Same plan, written for VCS/Xcelium/Questa (Verilator 4.038 and Icarus 11
cannot execute classes, `randomize()` or covergroups — see `README_p3.md`
"Known Deviations" for the simulator situation).

* `package mac_tb_pkg` — constants mirrored from the RTL; DPI imports
  (`mac_ref_write/read/run/num_writes/write_idx/write_val/write_tile/write_row/ovf/chunks/busy_cycles/reset`,
  all scalar-int so any DPI implementation works).
* `class axil_txn` — `rand` addr/data/strb/is_write, `aw_delay/w_delay/ar_delay ∈ [0:3]`,
  `ready_pct ∈ [40:100]`, `strb dist {F := 6, [1:E] := 4}`, and an address
  distribution weighted over the real map (registers 30, undefined regs 1,
  ACT 15, above-ACT 1, RESULT 8, BIAS 8, hole 1, WEIGHT 36).
* `class mac_cmd` — `k dist {0, [1:7], [8:64], [65:1023], 1024}`,
  `n dist {0, [1:7], 8, [9:63], 64}`, `wbase` biased 15 % into the wrap zone,
  `shift dist {0, [1:15], [16:31]}`, `bias_en`/`act_wb` weighted.
* `interface axil_if` with a clocking block; `drive()` task honours the
  transaction's own timing; a per-cycle `always` block is the monitor.
* Scoreboard identical in checks to the C++ one (index/value/cycle of each
  write, BUSY_CYC, memory read-back via `mac_ref_read`, OVF, final status).
* **Covergroups**
  * `cg_axi_handshake` — `{valid,ready}` bins (idle / wait_state / ready_no_valid / fire) for AW, W, B, AR, R; AW-vs-W ordering (aw_only / w_only / same_cycle); BRESP okay/slverr with `illegal_bins` for the other codes; cross AW×W.
  * `cg_acc_overflow` — sampled on `dut.res_we`: `res_data` bins INT32_MIN, [−2³¹,−2³⁰), [−2³⁰,0), 0, (0,2³⁰], (2³⁰,2³¹−1), INT32_MAX; `ovf_sticky` clear/set; every accumulator row; cross value×ovf.
  * `cg_fifo` — `cq_cnt` empty / partial[1..3] / full; push-when-full vs push-ok; pop-to-empty vs pop-deeper; simultaneous push+pop; `cmd_dropped`; soft-reset mid-command; cross count×push.
* Tests T1–T7 as above.  Run e.g.
  `vcs -sverilog mac_pe.v mac_array.v mac_accel.v tb_mac_accel.sv mac_ref_dpi.cpp -CFLAGS "-I." && ./simv +seed=1 +iters=60`.

**What was actually checked here:** the bench was elaborated with
[slang](https://github.com/MikePopoloski/slang) 11 (`pyslang`, installed
for this purpose) together with the three RTL files — it parses, resolves
every hierarchical/DPI reference and elaborates `tb_mac_accel` as the top
with zero errors and zero warnings.  It has **not** been executed on a
commercial simulator in this repo; the executable evidence is the C++
environment above.

### Full-SoC test — `sim_mac_soc.cpp` (`make mac-soc-v`)

Loads `mnist_accel.hex` into IMEM (same backdoor as `sim_uart_regress.cpp`,
UART prescale forced to 4), runs until the driver prints `END`, and checks
the `HW logits:` and `SW logits:` lines against `tests/mnist_golden.txt`
and that the driver printed `PASS`.

---

## Driver — `tests/mac_accel.h`, `tests/mnist_accel.c`

Register macros are one-to-one with the table above (`MAC_CTRL`,
`MAC_STATUS`, `MAC_CFG_K`, …, `MAC_ACT_BASE(buf)`, `MAC_RESULT_BASE`,
`MAC_BIAS_BASE`, `MAC_WEIGHT_BASE`, `MAC_F_*`, `MAC_ST_*`).  Helpers:

* `mac_load_weights(W, N, K, wbase)` — walks `t, c, r, h` and emits one
  32-bit store per weight-SRAM word in the layout formula above
  (`mac_pack4` zero-fills past K).  Returns rows used.
* `mac_load_act(buf, a, K)`, `mac_load_bias(b, N)` — word stores.
* `mac_run(K, N, wbase, flags)` — four CFG stores + `CTRL=START`.
* `mac_wait_done()` — poll `STATUS.DONE`, then W1C it.
* `mac_result(n)`, `mac_act_byte(buf, i)`.

`mnist_accel.c` flow:

1. Check `MAC_ID == 0xAC080801`.
2. `t_w`: load W1 (392 rows at 0) and W2 (8 rows at 392).
3. `t_in`: bias B1, image → ACT0.
4. `t_l1`: `mac_run(784, 32, 0, BIAS_EN|RELU|ACT_WB|SRC0|DST1|SHIFT(11))`, wait.
5. `t_l2`: bias B2 (the single BIAS SRAM is why the two layers aren't queued
   in the FIFO), `mac_run(32, 10, 392, BIAS_EN|SRC1)`, wait.
6. `t_rd`: read 10 logits.  `hw_total = t_in + t_l1 + t_l2 + t_rd`
   (weights are a one-time cost and reported separately).
7. `t_sw`: the same integer MLP in C (`sw_mlp`, int32 accumulate, `>>`,
   ReLU, saturate, second layer).
8. Print logits (HW/SW), the 32 hidden int8s read back from ACT1, class vs
   label, cycle counts, speedup; `PASS` iff HW == SW == `mnist_expect_logits`
   and both classify as the label and OVF is clear.

Timing uses the accelerator's `CYCLE_LO` (the core has no `rdcycle`/CSRs).
Built with `-O2 -ffreestanding` so the software baseline is optimised.

### Benchmark result (Verilator, `make mac-soc-v`, 4.73 M cycles total)

```
HW logits: 1167 36 1904 2956 -3654 740 -5333 7178 -579 1161
SW logits: 1167 36 1904 2956 -3654 740 -5333 7178 -579 1161
HW hidden: 0 0 0 11 0 30 0 0 8 11 2 0 0 0 0 0 5 0 25 0 0 0 2 0 0 38 0 0 0 0 5 14
class: hw=7 sw=7 label=7
cycles: weights=2677111 input=70307 layer1=669 layer2=859 readback=675 hw_total=72510 engine_busy=492 sw=1782909
speedup: x24.5 (engine-only x3623.7)
PASS
```

| Phase | Cycles | Notes |
|---|---|---|
| Weight load (one-time) | 2,677,111 | 6,400 word stores + the tiling loop; ~418 cycles per stored word |
| Input (bias + 784-byte image) | 70,307 | 228 word stores — **97 % of the per-inference HW time** |
| Layer 1 (engine 453 busy) | 669 | 216 cycles of that is the CFG/START stores and the DONE poll |
| Layer 2 (engine 39 busy) | 859 | includes reloading 10 bias words |
| Readback (10 logits) | 675 | |
| **HW per inference** | **72,510** | |
| **SW per inference** | **1,782,909** | 25,408 MACs → ~70 cycles per MAC |
| Speedup, end to end | **24.5×** | |
| Speedup, engine only | **3,624×** | 492 cycles for 25,408 MACs = 51.6 MAC/cycle of a 64 MAC/cycle peak (81 %) |

Reading the numbers: this SoC's single-cycle core fetches every
instruction over AXI4-Lite through the crossbar (~5–6 cycles) and stalls
for every load/store (another ~5–6), so a `sw` to the accelerator costs the
same as a `sw` to DMEM, ~30+ cycles including the instructions around it.
That is why the *bus* is the bottleneck exactly as predicted when choosing
output-stationary over systolic: the MAC array finishes the whole network
in 492 cycles and then waits 70 k cycles for the next image to arrive one
word at a time.  The next real speed-up is not a better array; it's a DMA
(or a bursting AXI4 master) for the activation path — see "What's next".

---

## MNIST model — `tools/train_mnist_int8.py`

numpy-only (no torch); downloads MNIST from the ossci/cvdf mirrors into
`tools/mnist_data/` (gitignored); trains 784-32-10 with SGD+momentum, 6
epochs, batch 64, lr 0.05, seed 1; then post-training quantises:

```
a0     = round(pixel·127/255)                     int8 0..127      (sA0 = 1/127)
qW1    = round(W1/sW1),  sW1 = max|W1|/127        int8
qB1    = round(B1/(sW1·sA0))                      int32
acc1   = qB1 + Σ qW1·a0                           int32   ← HW layer 1
a1     = sat8(relu(acc1 >> SHIFT1))               int8    ← HW ACT_WB
SHIFT1 = max(0, ceil(log2(max relu(acc1) over 2000 calib images / 127)))  = 11
qW2    = round(W2/sW2),  sW2 = max|W2|/127        int8
qB2    = round(B2/(sW2·sA1)),  sA1 = sW1·sA0·2^SHIFT1
logits = qB2 + Σ qW2·a1                           int32   ← HW layer 2
```
Reported: fp32 test accuracy 96.6 %, **int8 exact-integer-pipeline test
accuracy 96.33 %** (all 10 000 test images through the same arithmetic the
RTL implements), `sW1=0.00928 sW2=0.01286`.  Emits `tests/mnist_weights.h`
(natural `[out][in]` layout — the driver re-tiles on the fly rather than
storing a second copy) and `tests/mnist_golden.txt` (`label logits[10] acc1[32]`).

---

## Findings (bugs and gaps surfaced by this phase)

1. **The core's M-extension decode has no DIVU/REMU (or MULHU/MULHSU).**
   `riscv_core.v`'s `alu_ctrl` ladder maps `is_m_type && funct3 ∈ {000,001,100,110}`
   to MUL/MULH/DIV/REM and nothing else, so with `funct7=0000001` the other
   funct3 values fall through to the plain R-type rows: **`divu` executes
   as `srl`**, **`remu` as `and`**, `mulhu` as `sltu`, `mulhsu` as `slt`.
   gcc emits `divu/remu` for any `uint32_t` `/` or `%`, which is how it
   showed up: the first driver build printed every decimal digit wrong
   (`label=7` came out as `2`) while all the letters — and the in-core
   comparison that printed `PASS` — were fine.  Not fixed in the core this
   phase (it's a Phase-1 datapath change); the driver avoids division
   entirely (`putd_` by repeated subtraction over powers of ten, `udiv_` by
   shift-subtract) and the disassembly is checked to contain zero
   `div/rem` instructions.  `alu.v` itself does implement signed DIV/REM
   (with the RISC-V div-by-zero results).
2. **DONE/push same-cycle race** in `mac_accel.v` — found by review, fixed
   (section above).
3. **Heap-indexed adder tree is a false loop for Verilator 4.038** —
   rewritten level-wise (section above).
4. **Toolchain has no newlib** (`/usr/riscv64-unknown-elf/include` absent):
   `<stdint.h>` fails on its `include_next`.  `tests/mac_types.h` selects
   gcc's own `<stdint-gcc.h>` when `__STDC_HOSTED__ == 0`, and the driver is
   built with `-ffreestanding`.
5. **Verilator 4.038 exposes a top module's `verilator public` internals on
   `__VlSymsp->TOP__<module>`**, not on the `V<module>` class — same
   convention `sim_axi_regress.cpp` already documents for sub-modules, but
   it applies to the top too.

## Known limitations / deliberate deviations

* Only the C++ environment executes here; the SV bench is slang-elaborated but not run (no commercial simulator).  Cycle-by-cycle comparison is against the model's *predicted* write timing, not a lockstep model.
* One BIAS SRAM shared by all commands → multi-layer networks with bias can't be fully queued in the FIFO (the demo runs layers back to back).  A BBASE field in CFG would fix it.
* No SRAM arbitration and no bounds check on weight rows (wrap mod 512) or K > 1024.
* One outstanding AXI write / read; 1-cycle read latency; no bursts (AXI4-Lite).
* `irq_o` is exposed but not routed into the single-source PLIC.
* K ≤ 1024, N ≤ 64, ROWS/COLS powers of two, `ROWS*COLS*DW` a multiple of 32.
* The 8×8 array is 81 % utilised on this network (tail chunks and the per-tile 15-cycle overhead); larger K amortises it.

## Building and simulating

```bash
make mac-lint                     # verilator -Wall on the three RTL files (clean)
make mac-test-v [SEED=n] [ITERS=n] # standalone constrained-random test + coverage report
make mac-soc-v                    # compile tests/mnist_accel.c, run the full SoC, check vs golden
make mnist-weights                # retrain + requantise (numpy; downloads MNIST once)
make axi-crossbar-v axi-uart-v dtm-test   # Phase-3 regressions, still pass on the 3x4 system
```
`mnist_accel.hex` is generated (gitignored); `tests/mnist_weights.h` is
committed so the driver builds without numpy.

## What's next

* **Systolic (weight-stationary) array** reusing `mac_pe.v` as the inner
  multiplier — worthwhile once there is a batch or a DMA to keep it fed.
* **DMA / AXI4 burst master** for the activation path — the only way to
  attack the 70 k-cycle input load that dominates the end-to-end time.
* Route `mac_irq` through a second PLIC source; add a BBASE field.
* Fix DIVU/REMU/MULHU/MULHSU in `riscv_core.v`'s `alu_ctrl` (needs unsigned
  ops in `alu.v` too).
