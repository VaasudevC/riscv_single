# Phase 3 Architecture Plan — `riscv_single`

## 0. Where the repo actually stands right now

Reading the repo top to bottom:

- **Phase 1** (`riscv_top.v`, `alu.v`, `control_unit.v`, `register_file.v`, `instruction_mem.v`, `data_mem.v`) is a single-cycle RV32I core with IMEM/DMEM wired *directly* to the core, no bus at all. This is the "known-good ISA" reference — keep it as the golden model for instruction-level regression, but it is not the target architecture anymore.
- **Phase 2** (`README_p2.md`, `riscv_axi_system.v`) is the current head of the design:
  - `riscv_core.v` — the core, modified to expose an IF port and a MEM port instead of raw memory wires.
  - `axil_crossbar_wrap_3x3.v` — a **flat 3×3** AXI4-Lite crossbar (3 masters in, 3 slaves out), generated with `axil_crossbar_wrap.py -p 3 3`.
  - Masters on the crossbar: **s00** = `axi_if_bridge.v` (instruction fetch, read-only), **s01** = `axi_master_bridge.v` (data load/store), **s02** = `jtag_dtm_stub.v` (currently a **passive placeholder**, not a real DTM).
  - Slaves on the crossbar: **m00** = IMEM (`axil_ram` @ `0x0000_0000`, 64 KB), **m01** = DMEM (`axil_ram` @ `0x0001_0000`, 64 KB), **m02** = UART (`uart_axil.v` @ `0x1000_0000`, 256 B).
  - Stalling today is done with `core_stall = if_stall | mem_stall`, generated inside `riscv_axi_system.v` by watching the IF and MEM bridge FSMs — **not** inside the crossbar.
  - Programs are loaded today via `$readmemh` reading `program.hex` / `uart_program.hex` straight into the RAM models — this is the "simulation-only file injection" the notes say to deprecate.
  - The repo's own "What's next" section already flags exactly two of the five items you were given: replacing `jtag_dtm_stub.v` with a real DTM, and adding a PLIC/CLINT on a fourth slave port. So the teacher's notes are literally the Phase 3 roadmap the repo already anticipated — good sign that your mental model is on the right track.

So: **the 3×3 crossbar and the UART are "good" (per the first tranche of notes) and don't need to be re-architected in their internals.** What's missing is (a) a real DTM instead of the stub, (b) the chip-boundary/pin definition, (c) halt logic, (d) breaking the flat 3×3 into a two-tier hierarchy, and (e) a PLIC. Below is the gap analysis against each of the five numbered items, then a concrete file-level plan.

---

## 1. Understanding the first tranche of notes (bus topology, in plain terms)

Restating what your teacher said, mapped onto your actual module names:

- IMEM and DMEM are only ever touched by the CPU core (fetch and load/store) — no other agent should be a master into memory in normal operation. That matches `axi_if_bridge.v` (s00) and `axi_master_bridge.v` (s01) today.
- "IMEM and DMEM need to be on a separate interconnect between core and DTM, because they belong to the same address space that the PC handles, along with all peripherals" — this is the instruction to **split the flat 3×3 into two crossbars**: a fast one that only has memory on it, and a slower one for everything else, rather than putting IMEM, DMEM, and UART all as flat siblings on one crossbar (which is what `axil_crossbar_wrap_3x3.v` currently does).
- "1 is the core, 2 is the DTM" — there are exactly **two bus masters that matter architecturally**: the core (which itself fans out into an instruction-fetch port and a data port — that's an implementation detail, not a third architectural master) and the DTM's System Bus Access (SBA) unit, which is a debug-only master used for memory-mapled peer access when the core is halted or for background memory writes.
- "Dual master can be used to read/write peripherals" — the memory bus needs **two master ports** feeding into it: one from the core's normal fetch/load-store path, one from the DTM's SBA path, so the debugger can inspect/patch IMEM and DMEM directly over JTAG without the core's cooperation.
- "Load the program through JTAG... need a way to take a binary and implement into IMEM/DMEM... openocd is standard" — this replaces `$readmemh` + testbench injection with a real debug-transport-module (DTM) that exposes RISC-V Debug Module (DM) registers over JTAG, which OpenOCD drives to write ELF sections into memory over the SBA path.
- "DTM-DMI connections route to IMEM and DMEM, bus interactions in detail" — the **DMI (Debug Module Interface)** inside the DTM talks to the Debug Module, and the Debug Module's SBA (System Bus Access) unit is what actually becomes the second AXI master hitting the memory crossbar. `jtag_dtm_stub.v` today is a placeholder for exactly this SBA master — it needs to become real.

---

## 2. Gap analysis, item by item (second tranche)

### Item 1 — Physical chip boundary & top-level pins
**Gap:** `riscv_top.v` (Phase 1) and `riscv_axi_system.v` (Phase 2) both currently expose internal signals loosely (VCD probes reference `uut.pc`, `uut.rf.registers[10]`, etc.) — there's no notion of "these five wires are the only debug pins, these two are the only functional pins."
**What's needed:** a new top module (call it `riscv_chip_top.v`) whose *only* ports are:
```
TCK, TMS, TDI, TDO, TRST        // 5-wire JTAG, off-chip to the OpenOCD host
UART_RX, UART_TX                // functional I/O
VDD, GND                        // power
```
Everything else (core, crossbars, memories, PLIC, UART core) is instantiated *inside* this module and is invisible from outside the chip boundary. This is purely a wrapper/integration change — no internal module needs its logic altered for this item, just re-parented under a clean top with a minimal pin list.

### Item 2 — Dual-input halt logic (OR-gate, two-way handshake)
**Gap:** There is currently no halt signal at all in the design — the core runs to completion combinationally/every cycle; the only "stall" concept is `core_stall` (PC/regfile freeze during a bus transaction), which is a *performance* stall, not a *debug* halt. These are different signals and must not be merged.
**What's needed:**
- A `Debug_Halt` wire driven by the DTM/DM (asserted when a debugger command like `halt` is issued).
- A `SBA_Master_Halt` wire, asserted while the SBA master is mid-transaction (so the core doesn't race the debugger's own memory writes).
- `halt_req = Debug_Halt | SBA_Master_Halt` (the OR-gate), feeding a new halt port on `riscv_core.v`.
- The path back must be **two-way**: the core needs a `halt_ack`/`core_halted` status output so the DM can confirm the core actually stopped (RISC-V debug spec calls this the `halted` bit in `dmstatus`) before OpenOCD proceeds with register/memory access.
- Explicitly: the crossbar (`axil_crossbar_wrap_3x3.v` or its replacements) must **not** generate any halt signal itself — it only ever sees `core_stall`-style bus-busy signals, never a debug halt. Keep those two concepts on separate wires all the way through.

### Item 3 — Hierarchical bus realignment
**Gap:** `axil_crossbar_wrap_3x3.v` is flat: 3 masters × 3 slaves, with IMEM/DMEM/UART all as equal siblings. This is what the notes call out to deprecate.
**What's needed — two cascaded crossbars:**
- **Tier 1 (memory domain, high-speed):** a crossbar with **2 master ports** (core IF+MEM combined via arbitration, or kept as 2 separate ports — either way this is the "1" in "1 is the core") **+ 1 more master port for the DTM's SBA unit** ("2 is the DTM"), and **2 slave ports** (IMEM, DMEM). Generate with `axil_crossbar_wrap.py -p 3 2` (3 masters: if-fetch, data, SBA; 2 slaves: IMEM, DMEM) — or `-p 2 2` if you arbitrate IF+MEM into one master port before the crossbar.
- **Tier 2 (peripheral domain, low-speed):** a small crossbar cascaded from **one master port coming down from Tier 1** (a single bridge master representing "everything that isn't memory"), fanning out to UART and the new PLIC. Generate with `axil_crossbar_wrap.py -p 1 2`.
- Practically: replace `axil_crossbar_wrap_3x3.v` with `axil_crossbar_wrap_mem.v` (`-p 3 2`) and `axil_crossbar_wrap_periph.v` (`-p 1 2`), and add a bridge master module (an AXI4-Lite pass-through) sitting between them.
- **Latency/stall handling:** don't build a new stall mechanism for the peripheral tier — `uart_axil.v` already implements AXI4-Lite ready/valid handshaking, and that alone is sufficient to stall the CPU pipeline whenever the UART is busy, exactly as `core_stall` already does today for the memory tier. No crossbar-driven halt is needed anywhere (reinforces item 2's constraint).

### Item 4 — On-chip PLIC
**Status: implemented and tested — see §6.7 for the actual wiring and its limits (one-way redirect, no CSR/trap state, no NMI source), §6.8 for the dedicated end-to-end test and the real `plic.v` bug it found.**
**Gap (historical, pre-§6.7):** No interrupt controller exists yet; `riscv_core.v` has no interrupt input, no vectoring, no ISR jump logic.
**What's needed:**
- Instantiate a RISC-V-compliant PLIC as a **new slave on the Tier 2 peripheral crossbar** (alongside UART).
- Wire UART's interrupt line (TX/RX ready, frame error, etc. — you already have the STATUS register bits `rx_frame_err`, `rx_overrun`, `rx_busy`, `tx_busy`, `rx_valid` in `uart_axil.v`, so the PLIC input is an OR/priority-encode of those) into one PLIC interrupt source.
- Add a separate, non-maskable interrupt (NMI) input path that bypasses PLIC priority masking entirely — typically wired directly into the core's trap logic for the most severe/critical faults, since true NMIs are usually not routed through a maskable PLIC at all in the RISC-V debug spec (worth flagging to your teacher: standard PLICs don't have a "NMI" concept internally — NMI is usually a separate hard-wired path straight to the core, and PLIC only aggregates the maskable set. You may want to confirm with them whether "wire the controller to process... NMI" means literally through the PLIC or alongside it).
- **Vectoring:** rather than the core reading a claim/complete register and polling, add a vector-address output from the PLIC (or from a small vector-table lookup block sitting between PLIC and core) so that on interrupt assertion the core's PC is forced directly to the correct ISR address — this requires a new input into `riscv_top.v`'s PC-mux logic (today the PC mux only chooses between `branch_target` and `pc+4`; it needs a third source, the vectored ISR address, gated by the new interrupt-pending signal).

### Item 5 — Toolchain: OpenOCD + GDB, ELF-based loading
**Gap:** `Makefile`/`hex_convert.py`/`$readmemh` is the entire current loading path — it is simulation-only and has no relationship to real silicon/FPGA bring-up.
**What's needed:**
- Keep `riscv64-unknown-elf-gcc` (already in use) but stop stopping at `.hex` — compile `testM.c`/`UART.C` straight to `.elf` and hand the `.elf` to OpenOCD/GDB, which write sections into IMEM/DMEM over JTAG → DTM → DM → SBA → Tier-1 crossbar, i.e. exactly the "item 1" dual-master path.
- Write `openocd.cfg` targeting the custom TAP: since this is a custom (non-standard-vendor) RISC-V TAP, the key line is the JTAG scan-chain declaration, e.g.:
  ```
  adapter driver ftdi        # or jlink / whatever probe you use
  jtag newtap riscv_single cpu -irlen 5 -expected-id 0x00000001
  ```
  `-irlen 5` must match whatever IR width `jtag_dtm_stub.v`'s replacement actually implements — this has to be decided together with the real DTM's IR decode width, it's not an arbitrary choice.
- `$readmemh`/`uart_program.hex` can stay for the Phase-1/Phase-2 *simulation regression suite* (there's real value in keeping a fast iverilog-based CI check) — the notes say to deprecate it as the loading mechanism for the real system, not necessarily delete it as a test tool.

---

## 3. Updated address map (proposed)

| Region | Base | Size | Bus tier | Notes |
|---|---|---|---|---|
| IMEM | `0x0000_0000` | 64 KB | Tier 1 (memory) | unchanged |
| DMEM | `0x0001_0000` | 64 KB | Tier 1 (memory) | unchanged |
| Peripheral bridge window | `0x1000_0000` | — | Tier 1 → Tier 2 | single master port down to Tier 2 |
| UART | `0x1000_0000` | 256 B | Tier 2 (peripheral) | unchanged offsets |
| PLIC | `0x1000_1000` (suggested) | 4 KB (typical PLIC footprint, can be smaller for 1–2 sources) | Tier 2 (peripheral) | new |

The DTM/DM itself is **not memory-mapped on this bus** — it lives entirely on the JTAG/DMI side and only reaches memory through its own SBA master port into Tier 1, per item 1's "dual master" instruction.

---

## 4. File-level change list

| File | Action |
|---|---|
| `jtag_dtm_stub.v` | Replace with real DTM: TAP FSM (5-bit IR per `-irlen 5`), DMI shift register, Debug Module with `dmcontrol`/`dmstatus`/`abstractcs`, and an SBA unit that becomes the second Tier-1 master. |
| `axil_crossbar_wrap_3x3.v` | Deprecate. Replace with `axil_crossbar_wrap_mem.v` (`-p 3 2`, generated) and `axil_crossbar_wrap_periph.v` (`-p 1 2`, generated). |
| *(new)* `axil_bridge_mem_to_periph.v` | Single-master pass-through bridging Tier 1's peripheral-window master port down into Tier 2. |
| *(new)* `plic.v` | RISC-V-compliant PLIC, 1–2 interrupt sources initially (UART + NMI), vectored output. |
| `riscv_core.v` | Add halt input (from OR-gate), `core_halted` status output, interrupt-pending + vector-address inputs feeding the PC mux, NMI input if wired separately from PLIC. |
| `riscv_top.v` | PC mux gets a third source (vectored ISR address); halt logic gating. |
| *(new)* `riscv_chip_top.v` | The physical top: 5 JTAG pins + UART_RX/TX + power only; instantiates everything else internally. |
| `riscv_axi_system.v` | Restructure to instantiate the two-tier bus instead of the flat 3×3; add halt OR-gate; remove any crossbar-originated stall/halt signal if present. |
| `Makefile` / build flow | Add an ELF-only target (no `objcopy`/`hex_convert.py` step) for the OpenOCD path; keep the existing hex path for the iverilog regression suite. |
| *(new)* `openocd.cfg` | TAP declaration with `-irlen 5`, target script for the custom core, SBA-based `load_image`. |

---

## 5. Suggested build order

1. **Item 1 first** (chip boundary) — it's pure wrapping, zero risk, and forces you to enumerate exactly which signals are internal vs. external before anything else changes.
2. **Item 3** (hierarchical bus split) next, while `jtag_dtm_stub.v` is still a stub — you can validate the mem/peripheral split with the *existing* stub sitting on Tier 1's second master port, since the stub is already "passive" (i.e., it can stand in for an idle SBA master during this step).
3. **Item 2** (halt OR-gate) — once the bus split is validated, add the halt path; it only needs to reach `riscv_core.v`, not touch the crossbars.
4. **Item 4** (PLIC) — additive, self-contained on Tier 2.
5. **Item 5** (real DTM + OpenOCD) last — replacing the stub with a real DTM and standing up the ELF/JTAG loading path is the highest-risk step and benefits from everything else already being stable and simulatable.

This keeps every intermediate state simulatable in iverilog exactly like the existing `tb_riscv_axi_system.v`/`tb_uart_axi.v` flow, so regression testing stays possible the whole way through.

---

## 6. Known Deviations from Spec

The first-pass integration of `references/`'s DTM/DM sources and a hand-rolled
PLIC (see `jtag_dtm.v`, `plic.v` at the repo root) deliberately departs from
full RISC-V debug-spec and PLIC-spec compliance in the ways below. Recorded
here as a single, explicit reference for later.

**Quick-reference checklist of what's deferred:**

1. No execution-based debug: no `dcsr`/`dpc`, no debug ROM, no abstract-command
   or program-buffer execution (GPR/CSR reads other than `misa` report a
   fixed 0, not real values) — see §6.1/§6.6.
2. PLIC's `irq_o`/`isr_vector_addr_o` are now wired into `riscv_core.v`'s
   `irq_i`/`isr_vector_addr_i`; NMI still has no real source (`nmi_i` is
   tied to `1'b0`) — see §6.2/§6.7.
3. `dm_csrs`'s `ndmreset_o` is now wired (was previously unconnected) — see
   §6.5.
4. Toolchain switched from Icarus to Verilator because of a packed-struct
   port/type incompatibility in `dm_csrs.sv` (and elsewhere); the new
   Verilator test harnesses replicate the original testbenches' stimulus and
   checks rather than porting the `.v` files themselves — see §6.4.
5. Real OpenOCD/GDB toolchain (openocd.cfg, sim_openocd_bridge.cpp,
   test_openocd_flow.sh) works end-to-end: real JTAG load via SBA, real
   `reset halt`, real `continue` — see §6.6 for five issues found only by
   dropping the hand-scripted proof test for genuine OpenOCD/GDB, plus a
   sixth, unrelated pre-existing UART timing bug found in the process.
6. Interrupt vectoring is a one-way PC redirect only, not a real RISC-V
   trap: no `mstatus`/`mepc`/`mcause`, no `mret`, no return path back to the
   interrupted instruction — see §6.7. Now exercised end-to-end by a
   dedicated test (`tests/interrupt_test.S`/`test_interrupt_flow.sh`),
   which found and fixed a real off-by-one in `plic.v`'s ENABLE register
   write — see §6.8.

### 6.1 Halt handshake is NOT full "execution-based debug"

Upstream `pulp-platform/riscv-dbg`'s halt/resume model assumes the attached
hart supports the RISC-V debug spec's *execution-based debug*: on
`debug_req_o`, the core traps, saves `dpc`/`dcsr`, and redirects its PC to a
fixed debug-ROM address (`dm::HaltAddress = 0x800`), where it executes ROM
code (`dm_mem.sv`'s `debug_rom`/`debug_rom_one_scratch` — not adapted here)
that polls go/resume flags and writes back a `HaltedAddr` status word over
`dm_mem`'s own SRAM-slave port. That write is what ultimately sets
`dm_mem`'s `halted_o`, which `dm_top.sv` wires *internally* (not as a
top-level port) into `dm_csrs`'s `halted_i` — the bit `dmstatus.anyhalted`
is built from.

`riscv_core.v` is a bare single-cycle core with no CSRs, no trap logic, and
no debug-mode PC redirect. Adding all of that was explicitly out of scope
for this integration. Consequently:

- **What's implemented**: a direct, simplified two-way handshake exactly as
  described in section 2 above — `jtag_dtm.v` bypasses `dm_top.sv`/`dm_mem.sv`
  entirely and instantiates `dm_csrs` + `dm_sba` directly. `debug_halt_o` =
  `dm_csrs`'s `haltreq_o` (DMI-driven). `riscv_core.v` gained `halt_req`
  (input) and `core_halted` (output) ports: `halt_req` freezes the PC in the
  same always-block that already handles `core_stall`, and `core_halted` is
  registered one cycle behind `halt_req`, confirming the freeze took effect.
  `core_halted` is looped back into `jtag_dtm.v` and fed directly to
  `dm_csrs`'s `halted_i` — so **`dmstatus.anyhalted` DOES correctly reflect
  real core state**, which is actually *better* than what a `dm_top.sv`-based
  wiring could ever provide (that internal path can't be driven at all
  without a debug-ROM-capable core).
- **What's NOT implemented**: the abstract-command/program-buffer execution
  engine (`dm_mem.sv`, `debug_rom*`). No `dcsr`/`dpc`, no debug-mode PC
  redirect, no GDB single-step or register-read-while-halted support.
- **Practical consequence**: the wire-level `halt_req`/`core_halted`
  handshake is real, correct, and independently verified in simulation
  (`sim_jtag_dtm.cpp`), and — as of the OpenOCD/GDB toolchain work in
  §6.6 — also verified against real, unmodified OpenOCD/GDB, including a
  genuine `reset halt` and `load`+`continue` over JTAG. What still doesn't
  work is interactive register inspection with *real* values: GPR/CSR
  reads other than `misa` report a fixed 0 (§6.6), not actual register
  content, since there is still no debug-ROM execution engine behind them.
  What does work end-to-end is exactly what item 5 actually needed: SBA-based
  program loading (§6.3) plus a real reset-to-halted-at-`_start` sequence.

### 6.2 PLIC is a from-scratch, spec-referenced module — not an adaptation of `rv_plic.sv`

`references/rv_plic.sv` is lowRISC's PLIC, built on TileLink-UL
(`tlul_pkg::tl_h2d_t`/`tl_d2h_t`) and depends on four more files not present
in `references/` (`rv_plic_reg_top`, `rv_plic_reg_pkg`, `rv_plic_gateway`,
`rv_plic_target` — essentially all its actual register/gateway/priority
logic). It was kept in `references/` purely as a register-semantics reading
reference and is **not** adapted as source anywhere.

`plic.v` (repo root) is instead hand-written directly against the
[RISC-V PLIC spec](https://github.com/riscv/riscv-plic-spec), scoped to this
project's actual need — **1 interrupt source (UART)**, 1 target — using a
*compacted* register map (priority/pending/enable/threshold/claim-complete
at offsets 0x00/0x04/0x08/0x0C/0x10) rather than the real spec's sparse
byte layout (which reserves 4 KB for priority registers alone, assuming up
to 1024 sources — impractical here). See `plic.v`'s header comment for the
exact map.

**NMI is explicitly NOT routed through the PLIC.** Real PLICs have no NMI
concept — NMI is conventionally a separate, hard-wired path straight into
the core's trap logic, bypassing priority masking entirely. `plic.v` adds a
second output, `isr_vector_addr_o`, alongside `irq_o`: since this PLIC has
exactly one source, there is no real per-source vector table to look up, so
it's a hardcoded constant (`0x0000_0040`) rather than software-programmed
state. Both `irq_o` and `isr_vector_addr_o` are now wired straight into
`riscv_core.v`'s `irq_i`/`isr_vector_addr_i` (see §6.7) — `riscv_axi_system.v`
ties `nmi_i` to `1'b0` since no NMI source exists anywhere in this SoC yet.

### 6.3 SBA_Master_Halt is derived from the SBA-AXI bridge, not `dm_sba`'s internal `sbbusy_o`

`dm_sba.sv`'s own busy flag (`sbbusy_o`) is an internal signal between
`dm_csrs` and `dm_sba` inside the (unused, per §6.1) `dm_top.sv` wrapper —
not exposed at any top-level port. Since `jtag_dtm.v` bypasses `dm_top.sv`
and instantiates `dm_csrs`/`dm_sba` directly, it could in principle expose
`sbbusy_o` itself — but `sba_axil_bridge.v` (the new SBA-to-AXI4-Lite
bridge, mirroring `axi_master_bridge.v`'s FSM/stall convention) already
tracks its own transaction-in-flight window (`state != IDLE`, spanning the
same request-through-response cycles as `sbbusy_o` would), so
`SBA_Master_Halt` is taken from there instead — functionally equivalent,
and keeps the "the bridge owns its own busy signal" convention consistent
with how `axi_if_bridge.v`/`axi_master_bridge.v` already expose `if_stall`/
`mem_stall` in this codebase.

### 6.4 Toolchain: Verilator, not Icarus, for anything touching the DTM

Icarus Verilog 11.0's `-g2012` mode cannot elaborate `references/`'s
SystemVerilog as-is — not a narrow gap, but a fundamental one, confirmed via
several two-line repros unrelated to this project:

- `parameter int unsigned X` (18 sites across `dm_csrs.sv`/`dm_mem.sv`/
  `dm_sba.sv`/`dm_top.sv`) — parser rejects the two-token unsigned parameter
  type outright.
- SystemVerilog type parameters (`parameter type dtype = ...`) — unsupported
  entirely (affects a from-scratch `fifo_v3.sv` substitute, not upstream
  content).
- `case (...) inside [A:B]:` range-case syntax — unsupported entirely
  (2 sites in `dm_csrs.sv`).
- **Any use of a package-scoped packed-struct/enum type in a module** —
  ports, type casts, and even plain internal variable declarations all crash
  Icarus's elaborator with an internal assertion (`elab_type.cc:86`). This
  is the fundamental blocker: fixing it inside `dm_csrs.sv` alone would mean
  converting ~12 internal type declarations and ~74 field-access sites
  (essentially its entire register-file logic) from packed structs to flat
  bit-vectors — a full rewrite, not a compatibility patch.

Given that, `dm_pkg.sv`/`dm_csrs.sv`/`dm_sba.sv`/`dmi_jtag_tap.sv`/
`dmi_jtag.sv` are kept **byte-identical** to `references/` at the repo root,
and everything touching them (`jtag_dtm.v`, `fifo_v3.sv`, `dtm_glue_cells.sv`,
`sba_axil_bridge.v`, and the SoC as a whole once `jtag_dtm.v` is in the
instantiation graph) is verified with **Verilator 4.038** instead of the
existing Icarus-based `Makefile` flow. Practical consequences:

- The existing `axi-crossbar`/`axi-uart` iverilog `Makefile` targets (driving
  `tb_riscv_axi_system.v`/`tb_uart_axi.v` unmodified) only work again if
  `riscv_axi_system.v`'s `jtag` instantiation is reverted from `jtag_dtm.v`
  back to `jtag_dtm_stub.v` (kept untouched in the repo for exactly this
  rollback). `tb_riscv.v` (legacy `riscv_top`, no AXI, no DTM) is entirely
  unaffected either way.
- Verilator 4.038 (2020) predates full timing-control support (`--timing`,
  added ~4.200+) and cannot run `@(posedge clk)`-style Verilog testbenches
  either — confirmed via `%Error-UNSUPPORTED` on exactly those constructs in
  the existing testbenches. New Verilator-driven regressions
  (`sim_axi_regress.cpp`, `sim_uart_regress.cpp`, `sim_jtag_dtm.cpp` +
  `Makefile` targets `axi-crossbar-v`/`axi-uart-v`/`dtm-test`) drive the
  clock from C++ instead, replicating the same checks as the original
  testbenches rather than reusing their `initial`-block timing controls.
- A handful of `` `verilator public``/`` `verilator public_module`` markers
  were added to `axil_ram.v`, `register_file.v`, `riscv_core.v`, and
  `uart_axil.v` (repo-root/vendored files, not `references/`) purely so the
  C++ harnesses can reach internal memory arrays/registers for test setup
  and checking — a comment to every other tool, zero functional effect.

### 6.5 `ndmreset_o` — now wired (was previously unconnected)

`dm_csrs.sv` exposes `ndmreset_o` (the "non-debug-module reset" the RISC-V
debug spec has OpenOCD assert to reset the hart while leaving the DM itself
running) and a matching `ndmreset_ack_i` input. An earlier revision of this
file tied both off (`ndmreset_o` unconnected, `ndmreset_ack_i = 1'b0`); as
of the OpenOCD/GDB toolchain work (§6.6), both are wired for real:

- `jtag_dtm.v` connects `dm_csrs`'s `.ndmreset_o(ndmreset_o)` (a new output
  port on `jtag_dtm.v` itself) and self-acks immediately
  (`.ndmreset_ack_i(ndmreset_o)`) — there is no separate hart-reset
  domain-crossing to report back from, since `riscv_axi_system.v`'s
  `core_reset` OR-gate (below) takes effect combinationally.
- `riscv_axi_system.v` now has a **separate** `dm_reset` input, distinct
  from the system-wide `reset`, feeding only `jtag_dtm`'s reset — this was
  required, not optional: with a single shared reset, `dm_csrs` cannot
  latch a `haltreq`/`ndmreset` request from a hart it's also being held in
  reset alongside, which makes real halt-on-reset structurally impossible.
  `riscv_axi_system.v`'s reset becomes `wire sys_reset = reset | ndmreset;`,
  routed to `riscv_core.v`, both AXI4-Lite crossbars (`xbar`, `periph_xbar`),
  and the peripherals (`uart_axil`, `plic`) — but deliberately **not**
  IMEM/DMEM (`axil_ram`), which stay on plain `reset` only, since resetting
  memory on every `ndmreset` pulse would erase whatever was just loaded over
  SBA (defeating the entire point of a hart-only reset the moment a second
  `reset halt` fires mid-session). The crossbars/peripherals were widened
  into `sys_reset` specifically so a debugger-issued reset gives a clean
  restart of everything bus-facing and control-plane, not just the hart —
  this was verified not to break the working OpenOCD/GDB flow (§6.6):
  5 consecutive `test_openocd_flow.sh` runs passed after the widening; one
  earlier run failed, but that failure did not reproduce and was traced to
  an environmental flake (not a deterministic RTL/reset-ordering issue),
  confirmed by re-testing the exact same broadened-reset configuration
  five times in a row afterward with no further failures.
- Existing call sites that don't exercise the DTM
  (`tb_riscv_axi_system.v`, `tb_uart_axi.v`, `sim_axi_regress.cpp`,
  `sim_uart_regress.cpp`) simply tie `dm_reset` to the same value as
  `reset` — harmless, since they never touch JTAG either.

Practical consequence: OpenOCD's `reset halt` (see openocd.cfg) now
performs a genuine hart-only reset via `dmcontrol.ndmreset` — the hart
comes out of reset directly into a halted state at its true reset vector,
which is what makes "load a fresh program, then run it from `_start`"
possible without any abstract-command PC write (see §6.6).

### 6.6 Real OpenOCD/GDB toolchain: five issues found only by dropping the
### hand-scripted proof test for genuine, unmodified OpenOCD + gdb-multiarch

`sim_jtag_dtm.cpp` (§6.1/§6.3) proves the DTM's wire-level behavior with a
hand-timed, hand-encoded DMI sequence — it never exercises OpenOCD's own
`riscv` target driver, which makes its own decisions about IDCODE
matching, examine sequencing, memory-access strategy, and register-cache
sync. Standing up `openocd.cfg` + `sim_openocd_bridge.cpp` (a
`remote_bitbang`-over-TCP bridge around the *real* `riscv_axi_system`, not
a fake-AXI-slave proof rig) against real `openocd`/`gdb-multiarch`
surfaced five issues invisible to the scripted test, in the order found:

1. **IDCODE mismatch.** `dmi_jtag.sv`'s own `IdcodeValue` parameter default
   (`0x00000DB3`) silently overrides `dmi_jtag_tap.sv`'s internal default
   (`0x00000001`) via pass-through, and `jtag_dtm.v` didn't override it
   back. OpenOCD's scan-chain interrogation checks the IDCODE against
   `-expected-id` and refuses to recognize the TAP at all on a mismatch.
   Fixed with `dmi_jtag #(.IdcodeValue(32'h00000001))` in `jtag_dtm.v`.

2. **Shared DM/core reset makes halt-on-reset structurally impossible.**
   See §6.5 — `jtag_dtm` and `riscv_core.v` sharing one `reset` means the
   DM can't be alive to receive a `haltreq` while the core is held back.
   Fixed by giving `jtag_dtm` its own `dm_reset` input and wiring
   `ndmreset_o` into a core-only `core_reset` OR-gate, then using
   OpenOCD's `reset halt` (which drives `dmcontrol.ndmreset` + `haltreq`
   together) instead of plain `halt`.

3. **Abstract commands silently "succeeding" is worse than rejecting them.**
   `jtag_dtm.v` originally tied `cmderror_i`/`cmdbusy_i` to constants
   reporting universal success (reasonable for the no-debug-ROM design,
   since nothing was expected to inspect the result closely). Once driven
   by real OpenOCD, this caused two distinct, non-obvious failures:
   - OpenOCD probes with a 64-bit-wide abstract register access
     specifically to detect XLEN; a fake "that worked" made it conclude
     XLEN=64 on this 32-bit-only core, corrupting GDB's `$g`
     (read-all-registers) packet entirely (`Truncated register N`).
   - Far more seriously, OpenOCD's `load` command turned out to prefer
     abstract "Access Memory" commands, and later **program-buffer
     execution** (`postexec=1` on an Access Register command), over SBA
     for writing program data. Both "succeeded" with nothing behind them
     (no `progbuf_o`/`data_o` consumer — no debug ROM), so a whole ELF
     `load` reported clean success while IMEM silently stayed all-zero.
     Confirmed by dumping IMEM immediately after resume before any of this
     was understood.
   Fixed with a layered `cmderror_i`: `CmdErrNotSupported` for any
   64-bit-or-wider access, any `AccessMemory` command, and any
   `AccessRegister` command with `postexec=1`; `CmdErrNone` (fake success,
   data 0) for everything else, since GDB's initial `$g` packet is
   unconditional and unskippable — rejecting *all* register access breaks
   the connection outright ("Could not read registers").

4. **`misa` needed a real answer, not a rejection.** Once XLEN=32 was
   fixed, GDB still failed the same way ("Architecture rejected
   target-supplied description") because OpenOCD uses `misa` (CSR 0x301)
   to help build the target-description XML it hands GDB, and `misa=0`
   produced one GDB's parser silently rejected. `jtag_dtm.v` special-cases
   a 32-bit `misa` read to return this core's real, static value
   (RV32IM: `MXL=1<<30 | M<<12 | I<<8` = `0x40001100`) instead of 0 or a
   rejection — this is reporting a fixed hardware fact (misa never changes
   at runtime on real silicon either), not faking execution state the way
   a GPR/`dpc` read would.

5. **OpenOCD still tried program-buffer access after all of the above** —
   `dm_csrs.sv`'s `abstractcs.progbufsize` is computed from `dm_pkg.sv`'s
   `ProgBufSize` package constant (`8`), which can't be overridden via
   parameters without editing either read-only reference file. Rejecting
   `postexec` commands (point 3) stopped them from *succeeding*, but
   OpenOCD's `write_memory_progbuf()` in this version doesn't treat that
   rejection as fatal — it just proceeds having only written setup
   registers, with GDB never told the write didn't happen. The actual fix
   is config-side, not RTL: `riscv set_prefer_sba on` in `openocd.cfg`,
   a documented OpenOCD command that makes the driver choose SBA — the
   only memory-access path this design actually implements and has
   verified working — from the start, without ever attempting progbuf.

**A sixth issue, found once all of the above worked, turned out to be
unrelated to the DTM/OpenOCD integration entirely:** at UART.C's real
`PRESCALE` (868, genuine 115200 baud @ 100 MHz), the UART TX path drops
most characters — confirmed independent of JTAG/SBA correctness, since
the ELF's `.text` and its embedded string data were verified byte-for-byte
correct in IMEM immediately after resume (`imem[62..65]` matched the
compiled binary exactly), and forcing `prescale_reg` to `4` after resume
made all 15 bytes transmit correctly. This is a **pre-existing timing bug
in `uart_axil.v`/`uart.v`, never caught before** because every other test
in this repo (`sim_uart_regress.cpp`, `tb_uart_axi.v`) already backdoors
`prescale_reg` down to `4` — this is the first time the design has ever
run at its actual configured baud rate. Rather than a simulation-only
backdoor, `load_elf.gdb` fixes the *test's* prescale the same way it loads
the program: a real SBA write to the memory-mapped `PRESCALE` register
(`0x1000_000C`) via `set *(unsigned int *)0x1000000c = 4`, through the
same JTAG/DMI/SBA path as everything else. The underlying UART timing bug
itself is unfixed and out of scope for this pass — worth a dedicated
investigation, but not a DTM/toolchain issue.

### 6.7 Interrupt vectoring is a one-way PC redirect, not a real RISC-V trap

Item 4's PLIC→core wiring is now in place (`riscv_core.v`/`riscv_top.v`
gained `irq_i`, `isr_vector_addr_i`, `nmi_i`; `plic.v` gained
`isr_vector_addr_o`; `riscv_axi_system.v` wires `plic0.irq_o`/
`isr_vector_addr_o` into `cpu.irq_i`/`isr_vector_addr_i` and ties `nmi_i`
to `1'b0`), but this is deliberately a minimal PC-redirect, not a
spec-complete trap:

- **Priority, highest first: `nmi_i`, then `irq_i`, then normal fetch.**
  `riscv_core.v`/`riscv_top.v`'s `pc_next` mux now checks `nmi_i` before
  `irq_i` before the existing `branch_taken ? branch_target : pc_plus_4`
  logic. `nmi_i` forces a hardcoded vector (`0x0000_0008`); `irq_i` forces
  `isr_vector_addr_i` (driven by the PLIC's hardcoded `0x0000_0040` — see
  §6.2). Both addresses were picked to avoid colliding with `_start`
  (`0x0`) or any program's `.text`, but neither is enforced by a linker
  script section reservation — a program that happens to place code at
  those exact offsets would collide. Acceptable for now since no test
  program in this repo does.
- **No real trap state.** There is no `mstatus`/`mie`/`mip`/`mepc`/`mcause`
  CSR file, no privilege-mode concept, and no `mret` — taking an interrupt
  is a permanent one-way jump, not a save-and-return. An ISR at
  `0x0000_0040` has no architected way to resume whatever was running
  before the interrupt fired. This mirrors `riscv_core.v`'s pre-existing
  scope (a bare single-cycle core with no CSRs at all — see §6.1) rather
  than a new gap introduced by this change.
- **`reg_write` suppression on the redirect cycle.** Both cores'
  `register_file` write-enable gained `& !irq_i & !nmi_i` (alongside
  `riscv_core.v`'s pre-existing `!core_stall & !halt_req`): the
  instruction whose `reg_write` happens to be asserted the cycle an
  interrupt is taken has not architecturally completed (`pc_next` is
  about to redirect away from it), so its writeback must not commit.
- **No NMI source exists yet.** `nmi_i` is tied to `1'b0` at
  `riscv_axi_system.v`'s only call site — the port exists (per this
  task's requirement) but nothing in the SoC currently drives it high.
  A future NMI source (e.g., a watchdog or ECC-error line) would tie in
  here without further core changes.
- **Regression coverage:** `dtm-test`, `axi-crossbar-v`, `axi-uart-v`, and
  the full `test_openocd_flow.sh` end-to-end OpenOCD/GDB flow were all
  re-verified after this change (and after the `sys_reset` broadening in
  §6.5). At the time this was written, none of the three UART bytes/PLIC
  interrupt paths were exercised by any test program — see §6.8 for the
  dedicated interrupt-triggering test added afterward, and the real bugs
  it found that this wiring alone didn't surface.

### 6.8 `tests/interrupt_test.S` + `test_interrupt_flow.sh`: a dedicated
### interrupt-triggering test, and three more bugs it found

§6.7 wired the PLIC into the core but was never exercised by a real
program — `tests/interrupt_test.S` (a new, fully self-contained hand-
assembly test, loaded exactly like `uart_program.elf` via `load_interrupt.
gdb`/`test_interrupt_flow.sh`, mirroring `test_openocd_flow.sh` exactly)
closes that gap, and in doing so found three more issues invisible to the
RTL-only wiring pass:

1. **The ISR is not a "multi-instruction routine" in the usual sense.**
   `riscv_core.v`'s `pc_next` mux (§6.7) forces PC back to
   `isr_vector_addr_i` (`0x0000_0040`) on *every single cycle* `irq_i`
   stays asserted — not just once. Concretely, this means the instruction
   at `0x40` gets fetched and re-executed over and over, and the core
   cannot advance to `0x44` until whatever runs at `0x40` itself causes
   `irq_i` to drop. `tests/interrupt_test.S` resolves this by making the
   `0x40` instruction a bare `lw x0, 0(t3)` reading `plic.v`'s CLAIM
   register (`0x1000_1010`): the load's *destination* is irrelevant and
   discarded (`register_file.v` already hardwires `x0` writes to a no-op,
   confirmed by reading that file directly before relying on it), but the
   AXI read reaching `plic.v` is what actually clears
   `claimed_reg`/`pending_reg` as a side effect, which is what finally
   drops `irq_o`/`irq_i` and lets the core move on. Only `t3` (the CLAIM
   register's address) needs to be pre-loaded by the main program *before*
   arming the PLIC — every instruction from `0x44` onward runs with
   `irq_i` already low, i.e. completely normal fetch/`reg_write`, free to
   compute whatever it needs locally. This is a materially different (and
   less restrictive) picture than §6.7's original wording implied, which
   read as if the whole ISR body were register-starved; only its first
   instruction is.

2. **`plic.v`'s ENABLE register write used the wrong bit.**
   `enable_reg <= w_data_reg[1]` should have been `w_data_reg[0]` — a
   plain off-by-one, never caught before because nothing prior to this
   test ever wrote to the PLIC's ENABLE register at all (`plic.v`'s own
   original scope note says as much: the interrupt-generation half was
   "independently testable," but only via `intr_src_1` directly, never via
   a real AXI write exercising this exact bit). Software writing the
   conventional "enable = 1" (`w_data_reg[0] = 1`, `w_data_reg[1] = 0`)
   silently left `enable_reg` at 0 forever — `plic_irq` (see below) never
   asserted at all until this was fixed. Fixed in `plic.v` directly (a
   real RTL bug, not a test workaround); `axi-crossbar-v`/`axi-uart-v`/
   `dtm-test`/`test_openocd_flow.sh` were all re-verified unaffected,
   since none of them ever touch the PLIC's registers.
3. **`uart_axil.v`'s STATUS register bit for `tx_busy` is 0x02, not
   0x08.** Per that file's own read-side concatenation
   (`{rx_frame_error, rx_overrun_error, rx_busy, tx_busy, rx_valid_reg}`,
   MSB first), bit 3 (`0x08`) is `rx_overrun_error` and `tx_busy` is
   really bit 1 (`0x02`). `tests/UART.C`'s `print_char` checks `& 0x08`
   and calls it "tx_busy" — this is a pre-existing, harmless-until-now
   mislabeling: `rx_overrun_error` never asserts in any test in this repo,
   so that busy-wait has always been a no-op, and it never mattered
   because a C-compiled print loop's own incidental per-character overhead
   happens to exceed the UART's real accept latency even at the fast
   `prescale=4` test rate. `tests/interrupt_test.S`'s tighter, hand-written
   assembly loop does not have that same accidental margin: with the same
   `0x08` mask, roughly half the greeting's characters were observed being
   silently overwritten before the UART accepted them. Fixed by masking
   the real `tx_busy` bit (`0x02`) in `tests/interrupt_test.S` only —
   `tests/UART.C` was deliberately left unchanged, since it's a separate,
   already-passing regression and fixing its comment/mask is out of scope
   for this pass (flagging it here so it doesn't get "rediscovered" as a
   surprise later).

   A related, more subtle timing issue surfaced while building this test:
   `print_char` returns as soon as its AXI write *handshake* completes,
   not once that character has actually finished transmitting, so
   `tx_busy` from the previous character (the greeting's own trailing
   `!`) can still be high immediately afterward. Arming the PLIC while
   that tail transmission was still in flight let the ISR fire off *that*
   transmission instead of the intended trigger byte, silently discarding
   the real trigger write before it ever reached the UART (observed
   directly: the ISR ran and printed `!` correctly, but the intended
   trigger character never appeared in the captured UART output at all).
   Fixed with an explicit busy-wait immediately before arming the PLIC,
   ensuring the previous character's transmission has fully settled first.

**Design of the test** (`tests/interrupt_test.S`): prints "Hello Rajendra
Sir!" with the PLIC still disabled (`enable_reg` resets to 0, so nothing
can fire early), arms the PLIC (`priority=1`, `enable=1`), then sends the
greeting's own trailing `\n` — deliberately reusing an already-expected
byte as the trigger rather than an extra visible artifact, so the
interrupt's occurrence is proven purely by the `!` that follows it, not by
any unusual byte in the stream. Expected UART output:
`"Hello Rajendra Sir!\n!"` — checked by `test_interrupt_flow.sh` (a
structural copy of `test_openocd_flow.sh`, loading `interrupt_test.elf` via
`load_interrupt.gdb` instead of `uart_program.elf`/`load_elf.gdb`; the same
`sim_openocd_bridge.cpp`/`obj_dir_dbg/Vriscv_axi_system` binary is reused
unmodified for both, since it never embeds or depends on which ELF is
loaded over JTAG — only the GDB script's `file`/`load` commands determine
that). Written entirely in hand assembly rather than C specifically
because of point 1 above: a C compiler choosing its own registers around
the `0x40`/`0x44` boundary would risk silently reusing `t3` (or whichever
register ends up holding the CLAIM address) before the interrupt fires,
breaking the claim with no compile-time warning.

`riscv_axi_system.v`'s `plic_irq`/`plic_isr_vector_addr` wires gained
`verilator public` (same rationale as `debug_halt`/`halt_req`/
`core_halted` in §6.1: lets `sim_openocd_bridge.cpp`'s periodic progress
line report `plic_irq` directly), which is how bug 2 above was diagnosed —
watching `plic_irq` stay stuck at 0 for the entire run pointed straight at
the PLIC's enable path rather than the core's `irq_i` wiring.

---

## 7. Phase 4 — AXI4-Lite MAC accelerator (`mac_accel.v`)

Appended in the same spirit as §6: the decisions, the deviations from the
task's literal wording, and every bug found, in order. The reverse-
engineering-grade description of the resulting RTL/driver/verification
lives in `README_p4.md`; this section is the *why* and the log.

### 7.1 The four decisions taken before writing any RTL

The task asked for "a parameterized 2D MAC array (4x4 or 8x8), an FSM, an
AXI-Lite wrapper, an SV testbench with constrained-random stimulus and
covergroups, a bit-accurate reference model, a scoreboard comparing
cycle-by-cycle, a bare-metal driver, and a HW-vs-SW cycle benchmark", and
ended by asking whether to start with an MLP array or a systolic array.
Four facts about this repo/machine shaped the answers:

1. **Output-stationary "MLP" array first, systolic deferred.** On a
   single-cycle core whose every instruction fetch and every load/store is
   an AXI4-Lite transaction through the crossbar, the bus — not the MACs —
   is the bottleneck for batch-1 inference. A weight-stationary systolic
   array's fill/drain skew buys nothing here without a DMA or a batch. The
   PE (`mac_pe.v`) is deliberately just a registered multiplier so the
   systolic follow-on can wrap it rather than replace it. The benchmark
   confirmed the prediction to an almost embarrassing degree: 492 engine
   cycles vs 70 307 cycles to push the 784-byte image in over the bus.
2. **Executable verification in C++/Verilator; SystemVerilog bench shipped
   but not run.** Verilator 4.038 (2020) and Icarus 11 cannot execute
   classes, `randomize()` or `covergroup`s. Writing *only* the SV bench
   the task literally asked for would have produced code that never ran.
   So `sim_mac_accel.cpp` is the real environment (constrained-random AXI
   BFM, scoreboard against `mac_ref.h`, functional coverage counters
   printed as a table) and `tb_mac_accel.sv` is the same plan in SV with
   real covergroups and DPI-C to the *same* C++ model. The SV bench was
   elaborated with slang 11 (`pip install pyslang`) — zero errors, zero
   warnings after adding `automatic` to five loop-local declarations — but
   that is a front-end check, not a simulation, and `README_p4.md` says so.
3. **Fourth Tier-1 crossbar port (3×4) at `0x2000_0000`/64 KB** instead of
   squeezing into Tier 2. The Tier-2 window is 8 KB total and already holds
   UART+PLIC; the 784→32 layer alone is 25 088 B of int8 weights. Tiling
   weights through a 2 KB Tier-2 slot would have turned "load weights,
   start, poll" into "load tile, start, poll, repeat" and made the driver
   the complicated part. Being on Tier 1 also means the JTAG SBA master can
   load the accelerator directly. `axil_crossbar_wrap_3x4.v` was generated
   from the 3x3 wrapper by script (M03 blocks + `M_COUNT=4`).
4. **Real weights, trained here with numpy.** No numpy/torch was installed;
   `pip install --user numpy` was done, `tools/train_mnist_int8.py` trains
   784-32-10 in fp32 and post-training-quantises with per-tensor symmetric
   int8 and a power-of-two requantisation shift (SHIFT1=11) chosen from a
   2 000-image calibration pass. int8 exact-integer test accuracy 96.33 %.
   The generated `tests/mnist_weights.h` is committed (so the driver builds
   without numpy); the MNIST download cache is gitignored.

Two smaller structural choices worth recording: the **command FIFO** (4
deep) exists partly because the task wanted FIFO full/empty coverage and a
fake FIFO would have been dishonest — queued layer descriptors are a
genuinely useful primitive (one poll for a whole network) even though the
demo can't use it (single shared BIAS SRAM, see §7.3); and a **free-running
64-bit cycle counter in the accelerator's register file** because the core
has no CSRs at all (no `rdcycle`), and the benchmark needed a clock the
driver could read without touching the Phase-1 core.

### 7.2 Bugs found and fixed, in order

1. **Verilator false combinational loop in the adder tree.** The first
   `mac_array.v` built each row's tree as one heap-indexed
   `wire node[0:2*COLS-2]` with `node[i] = node[2i+1] + node[2i+2]`. Verilator
   4.038 treats the unpacked array as one signal and reports `UNOPTFLAT`
   (self-dependency). Rewritten as one packed vector per tree level
   (`g_lvl[lvl].v`), each level referencing only the previous level's
   vector — no false loop, and it's the more synthesis-friendly form anyway.
   Found by `verilator --lint-only -Wall`, before any simulation.
2. **Four width/range lint errors** in `mac_accel.v` (`st_n` add, the
   `st_n[9:3]` select on a 7-bit signal, `row_base + chunk` width, and a
   `st_r == ROWS-1` compare). All real; the `st_n[9:3]` one would have been
   a genuine functional bug for act writeback (silently truncated select).
   Fixed by an explicit zero-extended `st_n_idx` and sized operands.
   `make mac-lint` is now `-Wall` clean.
3. **DIVU/REMU are not implemented in the core — the driver's decimal
   printer printed garbage.** First full-SoC run: the driver's own
   comparison printed `PASS`, but every digit in the UART transcript was
   wrong (`label=7` → `2`, cycle counts nonsense) while every letter was
   right. `riscv_core.v`'s `alu_ctrl` ladder only recognises
   `is_m_type && funct3 ∈ {000,001,100,110}` (MUL, MULH, DIV, REM); for
   `funct3=101` (DIVU) it falls through to `(funct3==3'b101) ? SRL`, and
   `111` (REMU) to AND — so `u % 10` computed `u & 10`. gcc emits
   `divu/remu` for every `uint32_t` division. Not fixed in the core (that's a
   Phase-1 datapath change and this phase must not touch the core); the
   driver now uses a subtract-over-powers-of-ten printer and a shift-
   subtract `udiv_`, and the build is checked to contain zero div/rem
   opcodes. Recorded in `README_p4.md` "Findings" with the exact decode.
   `alu.v` does implement signed DIV/REM correctly, including the spec's
   div-by-zero results.
4. **DONE vs START same-cycle race** in `mac_accel.v`, found reading the RTL
   for the README rather than by a test: `done <= cq_empty` in the NEXT→IDLE
   branch is textually after the push's `done <= 1'b0`, so a START written
   on the exact cycle the last tile finishes would leave DONE=1 while the
   new command executed (BUSY would still be correct). Fixed by
   `done <= cq_empty && !(push && !cq_full)`. Neither harness could hit it
   (the driver W1Cs DONE before pushing; `wait_done` polls `DONE && !BUSY`),
   which is exactly why it's noted here: the tests were not the thing that
   found it. Both random seeds and the SoC run were repeated after the fix,
   identical results.
5. **Harness/toolchain nits**, each cost one build: Verilator 4.038 puts a
   top module's `verilator public` signals on `__VlSymsp->TOP__mac_accel`
   (not on `Vmac_accel`); the RISC-V toolchain has no newlib so `<stdint.h>`
   fails on `include_next` (solved with `tests/mac_types.h` →
   `<stdint-gcc.h>` under `-ffreestanding`); the SoC harness is run from
   the repo root by `make`, so the golden file is `tests/mnist_golden.txt`
   (first run failed to open it).

### 7.3 Deviations from the task's literal wording

* "Scoreboard compares DUT output against the reference model on a
  cycle-by-cycle basis": the model is a functional model plus a
  cycle-exact *timing formula* (`busy_cycles()` and the per-write cycle
  expression), not a lockstep cycle simulator. Every result write is
  checked on the cycle it occurs and `BUSY_CYC` is checked exactly; the
  formula was derived from the FSM and confirmed by the RTL on the first
  run (no tuning). The pipelined adder tree's intermediate values are not
  compared per cycle.
* "FIFO full/empty edge cases" — covered on the command FIFO (the only
  FIFO in the design); there is deliberately no data FIFO between the SRAMs
  and the array (the SRAMs *are* the buffers).
* "Weight buffer memory maps … so the RISC-V core can address them
  directly" — yes, but in the engine's tile-major layout; the driver
  re-tiles from the natural `[N][K]` array as it stores, rather than the
  accelerator supporting a natural layout (that would need a strided
  address generator and cost the 1-block-per-cycle streaming).
* Layers are run sequentially in the demo, not queued, because BIAS is one
  SRAM without a base-offset field. Queuing is exercised by the standalone
  test (T6) instead.
* `irq_o` exists but is not wired into the PLIC (single-source PLIC, §6.2).

### 7.4 Numbers (from `make mac-soc-v`, after all fixes)

`weights=2677111 input=70307 layer1=669 layer2=859 readback=675
hw_total=72510 engine_busy=492 sw=1782909 → x24.5 end to end, x3623.7
engine-only`. The 492 is exactly `1+4·(98+15) + 1+2·(4+15)`. SW is ~70
cycles per MAC because every instruction is an AXI fetch and every byte
load an AXI read. The lesson for a Phase 5 is spelled out in
`README_p4.md`: the next factor of ~30 is a DMA for activations, not a
different array.
