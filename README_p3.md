# Phase 3 — Real JTAG DTM, Two-Tier Bus, PLIC, Interrupt Vectoring, OpenOCD/GDB Toolchain

Builds on Phase 2's flat 3×3 AXI4-Lite crossbar SoC (see
[`README_p2.md`](README_p2.md), which this document assumes as background)
by replacing the passive `jtag_dtm_stub.v` with a real RISC-V Debug Module
(adapted from `pulp-platform/riscv-dbg`), splitting the bus into a memory
tier and a peripheral tier, adding a hand-rolled PLIC that is now fully
wired into the core's PC-vectoring logic, building a real OpenOCD/GDB
toolchain (JTAG load, halt, resume — no `$readmemh`/backdoor loading
anywhere in that path), and adding a dedicated end-to-end test that proves
the interrupt path actually works on real hardware-equivalent simulation.

This document is written to stand on its own for reverse-engineering
purposes: every register bit, every FSM, every address, and every known
bug/quirk found while building this phase is recorded directly below. For
the full historical narrative of *why* each deviation from the RISC-V
debug spec was made (as opposed to *what* the result is), see
[`references/riscv_single_phase3_architecture.md`](references/riscv_single_phase3_architecture.md)
— that file is the append-only lab notebook this README is distilled from.

---

## What changed since Phase 2

| Phase 2 (`README_p2.md`) | Phase 3 (this file) |
|---|---|
| `jtag_dtm_stub.v` — passive placeholder on the crossbar | `jtag_dtm.v` — real DTM: JTAG TAP → DMI → `dm_csrs` + `dm_sba` → `sba_axil_bridge.v` → AXI4-Lite |
| Flat `axil_crossbar_wrap_3x3.v` (IMEM, DMEM, UART all as equal siblings) | Two-tier bus: Tier-1 `axil_crossbar_wrap_3x3.v` (IMEM, DMEM, DTM's SBA) + Tier-2 `axil_crossbar_wrap_1x2.v` (UART, PLIC), bridged by a plain wire pass-through (both sides are AXI4-Lite already) |
| No halt/debug concept — only `core_stall` (bus-busy performance stall) | `halt_req = Debug_Halt \| SBA_Master_Halt` OR-gate feeding `halt_req`/`core_halted` ports on `riscv_core.v`, kept entirely separate from `core_stall` |
| No interrupt controller | `plic.v` — hand-rolled AXI4-Lite PLIC, now wired all the way into `riscv_core.v`'s `irq_i`/`isr_vector_addr_i` |
| No JTAG loading path — `$readmemh` only | Real OpenOCD + `gdb-multiarch` toolchain: `openocd.cfg`, `sim_openocd_bridge.cpp`, `test_openocd_flow.sh`/`test_interrupt_flow.sh` |
| iverilog/vvp only | Verilator 4.038 required for anything touching the DTM (iverilog kept working for the legacy non-AXI path and remains the rollback option via `jtag_dtm_stub.v`) |

## Architecture

```
┌────────────────────────────────────────────────────────────────────────────┐
│                          riscv_axi_system.v                                │
│                                                                            │
│  ┌─────────────┐   ┌─────────────────────────┐                            │
│  │ riscv_core  │   │  Tier-1: axil_crossbar_  │                           │
│  │             │s00│  wrap_3x3 (memory)       │                           │
│  │ IF fetch ───┼──►│  s00=IF bridge           ├──► m00 IMEM  axil_ram      │
│  │             │s01│  s01=MEM bridge          │                           │
│  │ MEM r/w ────┼──►│  s02=jtag_dtm SBA bridge ├──► m01 DMEM  axil_ram      │
│  │ halt_req───►│   │                          │                           │
│  │◄core_halted─┤   └──────────────┬───────────┘                           │
│  │ irq_i ◄─────┤                  │ m02 (0x1000_0000 window, 13-bit)      │
│  │isr_vec_addr◄┤                  ▼ (pass-through wires, same protocol)   │
│  │ nmi_i◄──0───┤     ┌─────────────────────────┐                          │
│  └─────────────┘     │  Tier-2: axil_crossbar_  │                         │
│                       │  wrap_1x2 (peripheral)   │                        │
│                       │  s00 = Tier-1's m02      ├──► m00 UART  uart_axil ─┼── irq ──┐
│                       │                          ├──► m01 PLIC  plic.v  ◄──┼─────────┘
│                       └─────────────────────────┘                         │  (intr_src_1)
│                                             plic0.irq_o/isr_vector_addr_o ─┼──► cpu.irq_i/isr_vector_addr_i
│                                                                            │
│  ┌──────────────────────────┐                                            │
│  │ jtag_dtm.v (reset=dm_reset)│  tck_i/tms_i/trst_ni/td_i/td_o/tdo_oe_o   │
│  │  dmi_jtag (TAP+DMI)       │◄──────────────────────────────────────────┤ (off-chip)
│  │  dm_csrs + dm_sba         │   debug_halt_o ──► halt_req OR-gate        │
│  │  sba_axil_bridge          │   sba_master_halt_o ──► halt_req OR-gate  │
│  │  (feeds Tier-1 s02)       │   core_halted_i ◄── riscv_core.v          │
│  │  ndmreset_o ──────────────┼──► sys_reset = reset | ndmreset            │
│  └──────────────────────────┘        (→ cpu, both crossbars, UART, PLIC — │
│                                        NOT IMEM/DMEM, see Reset section)   │
└────────────────────────────────────────────────────────────────────────────┘
```

### Address map

| Region | Base | Size | Bus tier | Module |
|---|---|---|---|---|
| IMEM | `0x0000_0000` | 64 KB | Tier-1 | `axil_ram` |
| DMEM | `0x0001_0000` | 64 KB | Tier-1 | `axil_ram` |
| Peripheral window | `0x1000_0000` | 8 KB (13-bit) | Tier-1 → Tier-2 bridge | pass-through wires |
| UART | `0x1000_0000` | 256 B (8-bit) | Tier-2 | `uart_axil.v` (register map: `README_p2.md`) |
| PLIC | `0x1000_1000` | 4 KB (12-bit, but PLIC's own `ADDR_WIDTH=8` only decodes the low 256 B — see PLIC section) | Tier-2 | `plic.v` |

The DTM/DM itself is not memory-mapped — it lives on the JTAG/DMI side and
only touches the bus through its SBA→AXI4-Lite bridge on Tier-1's `s02`.

---

## New files (repo root)

| File | Role |
|---|---|
| `jtag_dtm.v` | Top DTM wrapper: TAP → DMI → `dm_csrs`+`dm_sba` → SBA-AXI bridge; bypasses `dm_top.sv`/`dm_mem.sv` (see "Halt/debug model" below) |
| `sba_axil_bridge.v` | `dm_sba`'s req/gnt bus ↔ AXI4-Lite master; mirrors `axi_master_bridge.v`'s FSM structure exactly (see `README_p2.md`) |
| `dm_pkg.sv`, `dm_csrs.sv`, `dm_sba.sv`, `dmi_jtag_tap.sv`, `dmi_jtag.sv` | Byte-identical copies of `references/*.sv` — real upstream `riscv-dbg` logic, unmodified except `jtag_dtm.v`'s own `IdcodeValue` parameter override at the instantiation site |
| `fifo_v3.sv`, `dtm_glue_cells.sv` | Hand-written substitutes for PULP `common_cells` (`fifo_v3`, `dmi_cdc`, `tc_clk_inverter`, `tc_clk_mux2`) not present upstream |
| `plic.v` | Hand-rolled AXI4-Lite PLIC, written directly against the RISC-V PLIC spec (register map below) |
| `sim_axi_regress.cpp`, `sim_uart_regress.cpp` | Verilator C++ replicas of `tb_riscv_axi_system.v` / `tb_uart_axi.v` |
| `sim_jtag_dtm.cpp`, `tb_jtag_dtm.v` | Hand-scripted DTM proof test: bit-bangs the TAP directly, verifies `debug_halt_o` and an SBA→AXI write against a fake AXI slave |
| `sim_openocd_bridge.cpp` | `remote_bitbang`-over-TCP bridge around the *real* `riscv_axi_system`, for genuine unmodified OpenOCD/GDB (see Toolchain section) |
| `openocd.cfg`, `load_elf.gdb`, `load_interrupt.gdb`, `test_openocd_flow.sh`, `test_interrupt_flow.sh` | The real toolchain and its two automated end-to-end tests (see Toolchain section) |
| `tests/interrupt_test.S`, `tests/UART.C` | Test programs — `interrupt_test.S` proves the PLIC→core vectoring path; `UART.C` is Phase 2's original greeting demo |
| `jtag_dtm_stub.v` | Kept untouched as the rollback point (see Toolchain section below) |

---

## The Debug Module: `jtag_dtm.v`

### Why not `dm_top.sv`

Upstream `pulp-platform/riscv-dbg`'s `dm_top.sv` wires `dm_csrs`'s
`halted_i` internally from `dm_mem.sv`'s `halted_o`, which is only ever
driven by the target CPU *itself* trapping into a fixed debug-ROM address
(`dm::HaltAddress = 0x800`) and executing ROM code that writes back a
status word — i.e. genuine "execution-based debug," requiring `dcsr`/`dpc`
CSRs and a debug-mode PC redirect. `riscv_core.v` has none of that (see
`README.md`), and adding it was out of scope. `jtag_dtm.v` therefore
**bypasses `dm_top.sv`/`dm_mem.sv`/`debug_rom*.sv` entirely** and
instantiates `dm_csrs` + `dm_sba` directly, feeding `dm_csrs`'s `halted_i`
straight from `riscv_core.v`'s own `core_halted` output instead. Net
effect: `dmstatus.anyhalted` genuinely reflects real core state (arguably
*more* honest than the upstream wiring, which can never be driven at all
without a debug-ROM-capable core) — but there is no abstract-command
execution engine behind it, so interactive GPR/CSR *register inspection*
while halted does not work (see the abstract-command section below).

### The halt handshake (`halt_req` / `core_halted`)

`riscv_core.v` has two ports for this, kept **strictly separate** from
`core_stall` (the pre-existing bus-busy stall from Phase 2) per an
explicit design constraint — the two are never merged upstream of
`riscv_core.v`, only OR'd together once, inside its own PC-update
always-block:

```verilog
input  wire halt_req;     // = Debug_Halt | SBA_Master_Halt, from riscv_axi_system.v
output reg  core_halted;  // registered one cycle behind halt_req

always @(posedge clk or posedge reset) begin
    if (reset) begin
        pc <= 32'b0; core_halted <= 1'b0;
    end else begin
        if (!core_stall && !halt_req) pc <= pc_next;
        core_halted <= halt_req;   // one cycle behind, confirms the freeze already took effect
    end
end
```

`riscv_axi_system.v` forms the OR-gate:
```verilog
wire debug_halt;       // jtag_dtm.v's debug_halt_o = dm_csrs's haltreq_o (DMI-driven)
wire sba_master_halt;  // jtag_dtm.v's sba_master_halt_o = sba_axil_bridge's in-flight-transaction flag
wire halt_req = debug_halt | sba_master_halt;
```
`sba_master_halt_o` (from `sba_axil_bridge.v`) is **not** the same signal
as `dm_sba.sv`'s own internal `sbbusy_o` — that signal isn't reachable
from outside `dm_top.sv`/`dm_sba.sv` without editing a reference file, so
`sba_axil_bridge.v` exposes its own transaction-in-flight window
(`state != IDLE`) instead, which is functionally equivalent (asserted for
the same wall-clock span: request through response).

### Abstract commands: judged per command type, not blanket-approved

`dm_csrs`'s `cmderror_i`/`cmdbusy_i` inputs would naturally be tied to
constants reporting universal success (reasonable for a design with no
abstract-command executor at all) — but real OpenOCD actively probes with
specific abstract commands and reacts differently to a fake "success" vs.
a real rejection, so `jtag_dtm.v` computes `cmderror_i` from the live
`cmd_o`/`data_i` bus:

```verilog
wire cmd_aarsize_unsupported = (cmd.cmdtype == dm::AccessRegister) && (cmd.control[22:20] > 3'd2);
wire cmd_is_access_memory    = (cmd.cmdtype == dm::AccessMemory);
wire cmd_is_postexec         = (cmd.cmdtype == dm::AccessRegister) && cmd.control[18];
wire cmd_is_misa_read        = (cmd.cmdtype == dm::AccessRegister) && cmd.control[17] && !cmd.control[16]
                                 && (cmd.control[15:0] == 16'h301) && (cmd.control[22:20] <= 3'd2);
localparam logic [31:0] Rv32imMisa = 32'h4000_1100;  // MXL=1<<30 | M<<12 | I<<8

cmderror_i = (cmd_aarsize_unsupported || cmd_is_access_memory || cmd_is_postexec)
             ? dm::CmdErrNotSupported : dm::CmdErrNone;
data_i     = {32'h0, cmd_is_misa_read ? Rv32imMisa : 32'h0};
```

What this means concretely:
- **Any 64-bit-or-wider register access is rejected.** OpenOCD probes with
  one specifically to auto-detect XLEN; without this rejection it would
  conclude XLEN=64 on this 32-bit-only core, desyncing GDB's register cache.
- **`AccessMemory` and `postexec=1` commands are rejected.** These are
  OpenOCD's other two ways to write memory besides SBA (a direct memory
  command, and a program-buffer execution trigger) — since neither has a
  real executor behind it here (no debug ROM), rejecting them forces
  OpenOCD's `load` to fall back to SBA, the only memory-access path this
  design actually implements. (OpenOCD's target config also needs `riscv
  set_prefer_sba on` — see the Toolchain section — because otherwise it
  tries progbuf *first* and, per its own `-d3` trace, doesn't treat a
  rejected progbuf command as fatal; it just silently proceeds having
  written nothing.)
- **Plain register reads (GDB's `$g` packet) still report fake success
  with data 0.** GDB issues an unconditional read-all-registers packet the
  moment it sees a stop reply — there is no way to make it skip this, so
  these must keep "succeeding" or the session never gets past connecting.
  The one exception needing a *real* answer is `misa` (CSR `0x301`):
  OpenOCD uses it to pick which target-description XML to hand GDB, and
  `misa=0` gets silently rejected by `gdb-multiarch`'s parser. Reporting
  this core's real, static `MXL|M|I` value is honest (misa is
  architecturally constant hardware fact here, unlike a GPR/`dpc` read,
  which would be genuine runtime state this design has no way to produce).
- **Consequence:** `reset halt`, `load` (via SBA), and `continue` all work
  for real. Interactive GPR/CSR register inspection while halted does not
  (values other than `misa` always read back 0) — there is no execution
  engine to produce a real answer for those.

### Reset domains: `dm_reset` vs. `sys_reset`

`riscv_axi_system.v` has **two separate reset inputs**:

```verilog
input wire reset;      // full-chip reset (used by testbenches/normal boot)
input wire dm_reset;   // DM-only reset — jtag_dtm.v's ONLY reset source
```

This split exists because a single shared reset makes real halt-on-reset
structurally impossible: `dm_csrs` can't latch a `haltreq`/`ndmreset`
request from a hart it's also being held in reset alongside. `jtag_dtm.v`
exposes `dm_csrs`'s `ndmreset_o` as a new top-level output
(`ndmreset_ack_i` is tied straight back to `ndmreset_o` itself — an
immediate self-ack, since there's no separate hart-reset domain-crossing
to report on: the OR-gate below takes effect combinationally):

```verilog
wire ndmreset;                          // from jtag_dtm.v
wire sys_reset = reset | ndmreset;
```

`sys_reset` feeds `riscv_core.v`, **both** AXI4-Lite crossbars, and the
peripherals (`uart_axil`, `plic`) — deliberately **not** IMEM/DMEM
(`axil_ram`), which stay on plain `reset` only. This split is the whole
point: OpenOCD's `reset halt` should give a clean restart of the hart and
its bus-facing control logic (matching how a real warm/soft reset usually
clears peripheral state machines too) *without* erasing whatever program
was already loaded into memory over SBA — wiring `ndmreset` into the RAMs
too would defeat the purpose the moment a debugger issues a second `reset
halt` mid-session. Testbenches that don't exercise the DTM
(`tb_riscv_axi_system.v`, `tb_uart_axi.v`, `sim_axi_regress.cpp`,
`sim_uart_regress.cpp`) simply tie `dm_reset` to the same value as `reset`.

**`reset halt`'s exact mechanism** (in `openocd.cfg`, see below): asserts
`dmcontrol.ndmreset` + `haltreq` together, then releases `ndmreset` with
`haltreq` still set — the hart comes out of reset directly into a halted
state, PC never leaving its reset value (`0x0`, also where `_start` lives).
Plain `halt` would instead freeze the core wherever it already happened to
be, possibly mid-way through running on uninitialized/all-zero memory if
it booted before OpenOCD attached — not what a "load a fresh program, run
it" flow needs.

---

## The PLIC (`plic.v`)

Hand-written directly against the [RISC-V PLIC spec](https://github.com/riscv/riscv-plic-spec),
scoped to this project's actual need: **1 interrupt source (the UART), 1
target (the single hart)**. Uses a compacted register map, not the real
spec's sparse byte layout (which reserves 4 KB for priority registers
alone, assuming up to 1024 sources).

### Register map (`ADDR_WIDTH=8`, so only the low 8 address bits are decoded — `p_m01_awaddr[7:0]`/`p_m01_araddr[7:0]` in `riscv_axi_system.v`)

| Offset | Name | Access | Bit layout |
|---|---|---|---|
| `0x00` | PRIORITY0 | R/W | `[2:0]` priority of source 1 (0 = never interrupt, higher = higher priority) |
| `0x04` | PENDING | R | `[0]` source 1 pending (set by the source going active while enabled; cleared by claim or by the source going inactive) |
| `0x08` | ENABLE | R/W | `[0]` source 1 interrupt-enable. **A real bug was found and fixed here** — see below. |
| `0x0C` | THRESHOLD | R/W | `[2:0]` target's priority threshold. Resets to 0. |
| `0x10` | CLAIM | R (claims), W (completes) | `[0]` — reading it, if `pending && !claimed`, atomically sets `claimed_reg<=1`, clears `pending_reg<=0`, and returns 1 (returns 0 otherwise); writing 1 to it clears `claimed_reg` ("complete") |

`irq_o` (level-sensitive, to the core) is asserted exactly when:
```verilog
assign irq_o = pending_reg && !claimed_reg && (priority0_reg > threshold_reg);
```
`isr_vector_addr_o` is a **hardcoded constant, `32'h0000_0040`**, output
whenever `irq_o` is asserted — there is no real per-source vector table
(pointless with only one source); a real multi-source PLIC would instead
have software maintain one.

Pending-bit update logic (level-triggered gateway semantics):
```verilog
wire source_active = intr_src_1 && enable_reg;
if (source_active && !claimed_reg) pending_reg <= 1'b1;
else if (!source_active)           pending_reg <= 1'b0;
```
Note: once `claimed_reg=1`, **neither** branch above fires while the
source is still active — `pending_reg` simply holds whatever it was. This
is why claiming (setting `claimed_reg=1`) is what actually drops `irq_o`
(via the `!claimed_reg` term in `irq_o`'s own assign), independent of
whether the underlying source is still physically active — critical for
`tests/interrupt_test.S`'s ISR, which relies on exactly this to escape a
still-in-progress UART transmission (see below).

### Bug found and fixed: ENABLE register wrote the wrong bit

Original code: `6'h02: enable_reg <= w_data_reg[1];` — bit **1**, not bit
0. This was a plain off-by-one, never caught before this phase because
nothing prior to the interrupt-vectoring test ever wrote to the PLIC's
ENABLE register at all. Writing the conventional "enable=1" (`w_data_reg
= 32'h1`, i.e. bit 0 set, bit 1 clear) silently left `enable_reg` at 0
forever — `irq_o`/`plic_irq` never asserted at all until this was fixed.
**Fixed in `plic.v` directly** (a real RTL bug, not a test workaround):
`enable_reg <= w_data_reg[0];`. Found by adding `verilator public` to
`riscv_axi_system.v`'s internal `plic_irq` wire (same rationale as
`debug_halt`/`halt_req`/`core_halted` above — see `sim_openocd_bridge.cpp`'s
periodic progress line) and observing it stay stuck at 0 for an entire
test run despite the PLIC apparently being armed.

---

## Interrupt vectoring in `riscv_core.v` / `riscv_top.v`

Both cores gained three new ports:
```verilog
input wire        irq_i;             // maskable interrupt request (from the PLIC)
input wire [31:0] isr_vector_addr_i; // target PC when irq_i is taken (PLIC hardcodes 0x40)
input wire        nmi_i;             // non-maskable interrupt request (no source drives this yet — tied to 1'b0)
```

**This is a minimal one-way PC redirect, not a spec-complete RISC-V trap.**
There is no `mstatus`/`mie`/`mip`/`mepc`/`mcause` CSR file, no privilege-
mode concept, and no `mret` — taking an interrupt is a permanent jump with
no architected way back to whatever was running before it fired. This
mirrors `riscv_core.v`'s pre-existing scope (a bare single-cycle core with
no CSRs at all).

### The `pc_next` mux

```verilog
localparam [31:0] NmiVectorAddr = 32'h0000_0008;
wire [31:0] normal_pc_next = (branch && branch_taken) ? branch_target : pc_plus_4;
assign pc_next = nmi_i ? NmiVectorAddr :
                 irq_i ? isr_vector_addr_i :
                 normal_pc_next;
```
Priority, highest first: `nmi_i`, then `irq_i`, then normal fetch. Both
vector addresses (`0x8` for NMI, `0x40` for the PLIC's IRQ) were picked to
avoid colliding with `_start` (`0x0`) — but neither is enforced by any
linker-script reservation; a program that happens to place ordinary code
at those exact offsets would collide. No test program in this repo does.

### The single most important, easy-to-miss consequence: `pc_next` forces PC back to the vector on *every* cycle `irq_i` stays high

This is not "jump once, then run freely" — it is "PC is pinned to
`isr_vector_addr_i` for as long as `irq_i` reads 1," because the mux above
is evaluated combinationally every single clock edge. Concretely: the
instruction physically located at `0x40` gets **fetched and re-executed
repeatedly**, once per cycle, until whatever it does causes `irq_i` to
drop — only then can the core advance to `0x44`. `reg_write` is also
suppressed the entire time `irq_i` is high (see below), so this repeated-
execution instruction cannot itself compute anything new; it can only rely
on registers that were already loaded *before* the interrupt fired.

`register_file`'s write-enable reflects this directly:
```verilog
.reg_write (reg_write & !core_stall & !halt_req & !irq_i & !nmi_i)
```

**Practical design pattern (from `tests/interrupt_test.S`):** put exactly
one instruction at the vector address whose only job is to make `irq_i`
drop — in this PLIC's case, a bare `lw x0, 0(t3)` where `t3` was
pre-loaded (by the main program, *before* the interrupt was armed) with
the PLIC's CLAIM register address (`0x1000_1010`). The destination `x0` is
irrelevant and safely discarded (`register_file.v` hardwires `rd==0`
writes to a no-op regardless of `reg_write`'s value — confirmed directly
in that file rather than assumed); what matters is that the AXI *read
transaction itself* reaches `plic.v`'s CLAIM register as a side effect,
which is what actually clears `claimed_reg`/drops `irq_o`/drops `irq_i`.
Once `irq_i` drops, **every instruction from `0x44` onward runs with
completely normal fetch/`reg_write`** — free to `li`/compute anything
locally, exactly like ordinary code, since only the very first vector
instruction is register-starved. (An earlier draft of this design
mistakenly pre-loaded *multiple* registers for the ISR's entire body,
assuming the whole thing was constrained the way the first instruction
is — it isn't; only whatever runs before `irq_i` actually drops is.)

---

## The end-to-end interrupt test: `tests/interrupt_test.S`

A fully self-contained hand-assembly test (not C — a compiler choosing its
own registers around the `0x40` boundary would risk silently reusing the
register holding the CLAIM address before the interrupt fires, breaking
the claim with no compile-time warning). Loaded and run exactly like
`uart_program.elf`, via `load_interrupt.gdb`/`test_interrupt_flow.sh`
(structural copies of `load_elf.gdb`/`test_openocd_flow.sh`, differing
only in which ELF/GDB script is used — the same `sim_openocd_bridge.cpp`
binary is reused unmodified for both, since it never depends on which ELF
is loaded over JTAG).

### Program flow

1. Print `"Hello Rajendra Sir!"` with **no trailing newline yet** — the
   PLIC is still disabled (`enable_reg` resets to 0), so nothing can fire
   early no matter what the UART is doing.
2. **Busy-wait for the UART to go fully idle** before arming. This step
   was added after a real bug was found: `print_char` returns as soon as
   its AXI write *handshake* completes, not once that character has
   actually finished transmitting, so `tx_busy` from the greeting's last
   character (`!` in "Sir!") can still be high immediately afterward.
   Arming the PLIC while that tail transmission was still in flight let
   the ISR fire off *that* transmission instead of the intended trigger
   byte — observed directly: the ISR ran and printed `!` correctly, but
   the intended trigger character silently never reached the UART at all
   (overwritten in `uart_axil.v`'s `s_axis_tdata` register before it was
   ever accepted — writes there have **no backpressure protection at
   all**, see `README_p2.md`'s TX_DATA register note).
3. Arm the PLIC: `PRIORITY0=1` (> the threshold's reset value of 0),
   `ENABLE=1`.
4. Send the greeting's own trailing `\n` — reusing an already-expected
   byte as the trigger rather than an extra visible artifact, so the
   interrupt's occurrence is proven purely by the `!` that follows it, not
   by any unusual byte in the stream. `tx_busy` asserting for *this*
   specific write is what raises `intr_src_1 → pending → irq_o → cpu.irq_i`.
5. `isr_vector` (`0x40`): `lw x0, 0(t3)` — claims the interrupt (see the
   "practical design pattern" note above).
6. `0x44` onward (now running with `irq_i` already low, i.e. completely
   normal fetch/`reg_write`): busy-waits on real `tx_busy` (`STATUS &
   0x02` — **not** `0x08`, which is `rx_overrun_error`; see the bit-order
   note in `README_p2.md`) for the `\n` byte to finish transmitting before
   overwriting `TX_DATA` — the same overrun hazard as step 2, this time
   guarding the ISR's own write against the trigger byte still in flight.
   Then writes `!` to prove the vectored jump occurred, then parks in an
   infinite loop forever (no `mret` path exists).

Expected UART byte stream, checked by `test_interrupt_flow.sh`:
`"Hello Rajendra Sir!\n!"`.

### Bugs this test found (summarized; full blow-by-blow in the architecture doc §6.8)

1. `plic.v`'s ENABLE register write used bit 1 instead of bit 0 (RTL bug, fixed).
2. `uart_axil.v`'s STATUS bit for `tx_busy` is `0x02`, not `0x08` as
   `tests/UART.C`'s comment claims (`tests/UART.C` itself left unchanged —
   harmless there, see `README_p2.md`).
3. A real timing race: arming the PLIC before the *previous* character's
   transmission has fully settled lets the ISR consume the wrong
   transmission window, silently discarding the intended trigger byte
   (fixed with an explicit pre-arm busy-wait in `tests/interrupt_test.S`).
4. (Documentation-only) the original wording describing the ISR's
   register constraints overstated its scope — only the very first vector
   instruction is register-starved, not the whole ISR body (see above).

---

## Toolchain: real OpenOCD + `gdb-multiarch`

### `openocd.cfg`

```tcl
interface remote_bitbang
remote_bitbang_host localhost
remote_bitbang_port 9824          # sim_openocd_bridge.cpp's listener

set _CHIPNAME riscv
jtag newtap $_CHIPNAME cpu -irlen 5 -expected-id 0x00000001
set _TARGETNAME $_CHIPNAME.cpu
target create $_TARGETNAME riscv -chain-position $_TARGETNAME

riscv set_prefer_sba on           # forces SBA over progbuf (see abstract-commands section)

gdb_port 3333
init
reset halt                        # NOT plain `halt` — see Reset domains section
```
`-irlen 5` matches `dmi_jtag.sv`'s hardcoded `dmi_jtag_tap #(.IrLength(5))`
instantiation. `-expected-id 0x00000001` matches `jtag_dtm.v`'s explicit
`.IdcodeValue(32'h00000001)` override on the `dmi_jtag` instantiation —
`dmi_jtag.sv`'s own default (`0x00000DB3`) silently overrides
`dmi_jtag_tap.sv`'s internal default (`0x00000001`) via pass-through, so
without this override OpenOCD's IDCODE scan mismatches and refuses to
recognize the TAP at all. A commented-out `interface ftdi` block in the
same file documents how to swap to a real physical JTAG probe later.

### `sim_openocd_bridge.cpp`

A `remote_bitbang` TCP listener (port 9824 by default) wrapping the full
`riscv_axi_system` Verilator model — unlike `sim_jtag_dtm.cpp` (a fixed,
hand-timed DMI sequence against a fake AXI slave) or
`sim_axi_regress.cpp`/`sim_uart_regress.cpp` (bus regressions that
backdoor-load memory directly), this harness **never pokes memory and
never drives JTAG itself** — the only way a program gets into IMEM/DMEM
here is via a real, live OpenOCD session: JTAG → DTM → SBA → AXI4-Lite,
exactly as it would on real hardware. Protocol handled (per OpenOCD's
`remote_bitbang` driver spec): `'0'`–`'7'` set `{tck,tms,tdi}` from bits
`2,1,0` of `(char-'0')`; `'R'` samples `td_o` and replies `'0'`/`'1'`;
`'r'`/`'s'`/`'t'`/`'u'` set `{trst,srst}` per the spec's own table (`srst`
is intentionally ignored — reset sequencing is handled by `reset halt` via
`ndmreset` instead, see above); `'Q'` quits. Every JTAG byte is followed by
20 system-clock ticks of padding (dmi_jtag's CDC handshake needs real
edges on both the TCK and system-clock domains to make progress), and the
main loop otherwise free-runs 2000 ticks per `select()` poll iteration so
a resumed program keeps executing between JTAG bytes.

### `test_openocd_flow.sh` / `test_interrupt_flow.sh`

Both scripts: build the relevant ELF + the shared simulator binary, launch
the simulator in the background, launch OpenOCD in the background (waits
for its gdbserver log line rather than a fixed sleep), run
`gdb-multiarch -batch -x <script>.gdb` under a `timeout` (expected to be
killed — `continue` blocks forever since both test programs spin in
infinite loops by design), then grep the simulator's captured UART bytes
against the expected string. `load_elf.gdb`/`load_interrupt.gdb` both:
`file <elf>` **before** `target extended-remote` (without this,
`gdb-multiarch` defaults to i386 and rejects OpenOCD's RISC-V register
description — a real bug hit and fixed during this work, purely a GDB
invocation-order issue, not an RTL/protocol bug), `load <elf>` (real
SBA-driven write, verified byte-for-byte against `objdump` output), an SBA
write forcing `PRESCALE=4` (works around the real, pre-existing UART
timing bug — see `README_p2.md` — rather than hiding it with a simulation
backdoor), then `continue`.

### Known-good run

```bash
$ ./test_openocd_flow.sh
...
PASS: real JTAG load + reset-halt + resume produced "Hello AXI SoC!" over UART.

$ ./test_interrupt_flow.sh
...
PASS: PLIC->core interrupt vectoring verified over real JTAG -- ISR at 0x40 ran and printed '!'.
```

---

## Building and simulating

```bash
make dtm-test            # jtag_dtm.v proof: TAP -> DMI -> debug_halt_o, SBA -> AXI write
make axi-crossbar-v       # IF/MEM regression against the full two-tier system (Verilator)
make axi-uart-v           # UART TX regression against the full two-tier system (Verilator)
./test_openocd_flow.sh    # full OpenOCD/GDB pipeline against uart_program.elf
./test_interrupt_flow.sh  # full OpenOCD/GDB pipeline against tests/interrupt_test.S,
                           # proving the PLIC->core interrupt path over real JTAG
```

`program.hex`/`uart_program.hex`/`uart_program.elf`/`interrupt_test.elf`
regenerate from source via their own Makefile rules (`make uart_program.elf`,
`make interrupt_test.elf`, etc.) — no `git checkout` needed to recover them
after `make clean`.

The legacy iverilog targets (`make axi-crossbar`, `make axi-uart`) only
work again if `jtag_dtm_stub.v` is reinstated in `riscv_axi_system.v` —
see the `Makefile`'s own NOTE comment above those targets.

---

## What's working end-to-end vs. still scaffolded/inert

**Working, verified in simulation:**
- Full two-tier bus: IF fetch, data load/store, and DTM SBA access all
  correctly routed through Tier-1; UART and PLIC correctly routed through Tier-2.
- Real JTAG TAP → DMI → `dm_csrs` register access, real `reset halt` (genuine
  hart-only reset via `dmcontrol.ndmreset`), real SBA-driven `load`, real
  `continue` — all against genuine, unmodified `openocd`/`gdb-multiarch`.
- PLIC → core interrupt vectoring, proven end-to-end over real JTAG by
  `tests/interrupt_test.S`/`test_interrupt_flow.sh`.

**Scaffolded but not yet load-bearing:**
- No execution-based debug: no `dcsr`/`dpc`, no debug ROM, no abstract
  command/program-buffer execution — GPR/CSR register reads other than
  `misa` always report a fixed 0, not real runtime values.
- No real RISC-V trap semantics for interrupts: no `mstatus`/`mepc`/
  `mcause`/`mret` — taking an interrupt is a one-way jump (see above).
- `nmi_i` exists as a port but nothing in the SoC currently drives it.
- UART RX path is wired in `plic.v`'s STATUS-bit sense (`rx_busy`/
  `rx_valid`/`rx_frame_error`/`rx_overrun_error` all feed `intr_src_1`) but
  no test in this repo exercises actually receiving a byte.
- The real (non-backdoored) UART `PRESCALE` timing bug (see `README_p2.md`)
  remains unfixed at the RTL level — every test works around it rather
  than fixing `uart_axil.v`/`uart.v` directly.

## Known Deviations from Spec

See [`references/riscv_single_phase3_architecture.md`](references/riscv_single_phase3_architecture.md#6-known-deviations-from-spec)
§6 for the full, authoritative, chronologically-ordered list (halt-
handshake simplification, PLIC scope, `SBA_Master_Halt` derivation, the
toolchain switch, every OpenOCD/GDB integration bug found and fixed, and
the interrupt-vectoring test's findings) — not duplicated in full here to
avoid the two documents drifting apart; this README is a distillation of
that log for reverse-engineering purposes, not a replacement for it.
