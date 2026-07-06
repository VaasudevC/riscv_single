# Phase 3 — Real JTAG DTM, Two-Tier Bus, PLIC

Builds on Phase 2's flat 3×3 AXI4-Lite crossbar SoC by replacing the passive
`jtag_dtm_stub.v` with a real RISC-V Debug Module (adapted from
`pulp-platform/riscv-dbg`), splitting the bus into a memory tier and a
peripheral tier, adding a hand-rolled PLIC, and wiring a simplified
debug-halt handshake into `riscv_core.v`.

For the full design rationale, gap analysis, and every deliberate deviation
from spec, see [`references/riscv_single_phase3_architecture.md`](references/riscv_single_phase3_architecture.md)
— this file is a map of *what changed and where*, not a re-explanation of
*why*.

---

## What changed since Phase 2

| Phase 2 (`README_p2.md`) | Phase 3 (this file) |
|---|---|
| `jtag_dtm_stub.v` — passive placeholder on the crossbar | `jtag_dtm.v` — real DTM: JTAG TAP → DMI → `dm_csrs` + `dm_sba` → `sba_axil_bridge.v` → AXI4-Lite |
| Flat `axil_crossbar_wrap_3x3.v` (IMEM, DMEM, UART all as equal siblings) | Two-tier bus: Tier-1 `axil_crossbar_wrap_3x3.v` (IMEM, DMEM, DTM's SBA) + Tier-2 `axil_crossbar_wrap_1x2.v` (UART, PLIC), bridged by a plain wire pass-through (both sides are AXI4-Lite already) |
| No halt/debug concept — only `core_stall` (bus-busy performance stall) | `halt_req = Debug_Halt \| SBA_Master_Halt` OR-gate feeding new `halt_req`/`core_halted` ports on `riscv_core.v`, kept entirely separate from `core_stall` |
| No interrupt controller | `plic.v` — hand-rolled AXI4-Lite PLIC, addressable but **not yet wired to the core** (see below) |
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
│  └─────────────┘                  │ m02 (0x1000_0000 window, 13-bit)      │
│                                    ▼ (pass-through wires, same protocol)   │
│                       ┌─────────────────────────┐                         │
│                       │  Tier-2: axil_crossbar_  │                        │
│                       │  wrap_1x2 (peripheral)   │                        │
│                       │  s00 = Tier-1's m02      ├──► m00 UART  uart_axil  │
│                       │                          ├──► m01 PLIC  plic.v    │
│                       └─────────────────────────┘                         │
│                                                                            │
│  ┌──────────────────────────┐                                            │
│  │ jtag_dtm.v                │   tck_i/tms_i/trst_ni/td_i/td_o/tdo_oe_o   │
│  │  dmi_jtag (TAP+DMI)       │◄──────────────────────────────────────────┤ (off-chip)
│  │  dm_csrs + dm_sba         │   debug_halt_o ──► halt_req OR-gate        │
│  │  sba_axil_bridge          │   sba_master_halt_o ──► halt_req OR-gate  │
│  │  (feeds Tier-1 s02)       │   core_halted_i ◄── riscv_core.v          │
│  └──────────────────────────┘                                            │
└────────────────────────────────────────────────────────────────────────────┘
```

### Address map

| Region | Base | Size | Bus tier | Module |
|---|---|---|---|---|
| IMEM | `0x0000_0000` | 64 KB | Tier-1 | `axil_ram` |
| DMEM | `0x0001_0000` | 64 KB | Tier-1 | `axil_ram` |
| Peripheral window | `0x1000_0000` | 8 KB (13-bit) | Tier-1 → Tier-2 bridge | pass-through wires |
| UART | `0x1000_0000` | 256 B (8-bit) | Tier-2 | `uart_axil.v` |
| PLIC | `0x1000_1000` | 4 KB (12-bit) | Tier-2 | `plic.v` |

The DTM/DM itself is not memory-mapped — it lives on the JTAG/DMI side and
only touches the bus through its SBA→AXI4-Lite bridge on Tier-1's `s02`.

## New files (repo root)

| File | Role |
|---|---|
| `jtag_dtm.v` | Top DTM wrapper: TAP → DMI → `dm_csrs`+`dm_sba` → SBA-AXI bridge; bypasses `dm_top.sv`/`dm_mem.sv` (see architecture doc §6.1) |
| `sba_axil_bridge.v` | `dm_sba`'s req/gnt bus ↔ AXI4-Lite master, mirrors `axi_master_bridge.v`'s FSM |
| `dm_pkg.sv`, `dm_csrs.sv`, `dm_sba.sv`, `dmi_jtag_tap.sv`, `dmi_jtag.sv` | Byte-identical copies of `references/*.sv` — real upstream `riscv-dbg` logic, unmodified |
| `fifo_v3.sv`, `dtm_glue_cells.sv` | Hand-written substitutes for PULP `common_cells` (`fifo_v3`, `dmi_cdc`, `tc_clk_inverter`, `tc_clk_mux2`) not present upstream |
| `plic.v` | Hand-rolled AXI4-Lite PLIC, written directly against the RISC-V PLIC spec (not adapted from `references/rv_plic.sv` — see architecture doc §6.2) |
| `sim_axi_regress.cpp`, `sim_uart_regress.cpp` | Verilator C++ replicas of `tb_riscv_axi_system.v` / `tb_uart_axi.v` |
| `sim_jtag_dtm.cpp`, `tb_jtag_dtm.v` | New proof-of-integration test: bit-bangs the TAP, verifies `debug_halt_o` and an SBA→AXI write |
| `jtag_dtm_stub.v` | Kept untouched as the rollback point (see Toolchain section below) |

## The halt path (`halt_req` / `core_halted`)

`riscv_core.v` gained two new ports, kept strictly separate from the
existing `core_stall` (bus-busy) mechanism:

```verilog
input  wire halt_req;    // Debug_Halt | SBA_Master_Halt, driven from riscv_axi_system.v
output reg  core_halted; // registered one cycle behind halt_req
```

`halt_req` freezes the PC in the same always-block as `core_stall`;
`core_halted` loops back into `jtag_dtm.v` and feeds `dm_csrs`'s `halted_i`
directly — `dmstatus.anyhalted` reflects real core state. This is a
simplified, wire-level scheme, not full execution-based debug (no
`dcsr`/`dpc`, no debug ROM). Full rationale and consequences: architecture
doc §6.1.

## Toolchain: Icarus → Verilator

Icarus Verilog 11.0 cannot elaborate `references/`'s SystemVerilog once any
package-scoped packed struct/enum type is used anywhere in a module —
confirmed as a fundamental elaborator crash (`elab_type.cc:86`), not a
narrow syntax gap. Full breakdown of every incompatibility found: architecture
doc §6.4.

Consequence: the DTM sources and everything downstream of `jtag_dtm.v` in
the instantiation graph require **Verilator 4.038**. `jtag_dtm_stub.v` is
kept untouched in the repo specifically as a rollback point — reverting
`riscv_axi_system.v`'s `jtag` instantiation back to it restores the old
iverilog `axi-crossbar`/`axi-uart` targets. Verilator 4.038 also predates
`--timing`/`--binary` support, so it can't run the existing
`@(posedge clk)`-style testbenches either; `sim_axi_regress.cpp` and
`sim_uart_regress.cpp` are **new C++ harnesses that replicate** the original
testbenches' stimulus and pass/fail checks (same test program, same
expected values) — they do not port `tb_riscv_axi_system.v`/`tb_uart_axi.v`
themselves, which remain as-is for the iverilog rollback path.

## Building and simulating

```bash
make dtm-test        # jtag_dtm.v proof: TAP -> DMI -> debug_halt_o, SBA -> AXI write
make axi-crossbar-v   # IF/MEM regression against the full two-tier system (Verilator)
make axi-uart-v       # UART TX regression against the full two-tier system (Verilator)
```

`program.hex`/`uart_program.hex` regenerate from `tests/*.c` via
`make program.hex` / `make uart_program.hex` (or as a side effect of
`make axi-uart`) — no `git checkout` needed to recover them after
`make clean`.

The legacy iverilog targets (`make axi-crossbar`, `make axi-uart`) only work
again if `jtag_dtm_stub.v` is reinstated in `riscv_axi_system.v` — see the
`Makefile`'s own NOTE comment above those targets.

## What's working end-to-end vs. scaffolded-but-inert

**Working, verified in simulation:**
- Full two-tier bus: IF fetch, data load/store, and DTM SBA access all
  correctly routed through Tier-1; UART correctly routed through Tier-2.
- JTAG TAP → DMI → `dm_csrs` DMI register writes.
- `debug_halt_o` assertion on a DMI write to `dmcontrol.haltreq`.
- SBA-driven AXI4-Lite write, triggered purely over JTAG/DMI (the actual
  goal of this integration: background memory access without core
  cooperation).
- UART TX end-to-end through the new bus split.

**Scaffolded but not yet load-bearing:**
- `plic.v` is addressable on the bus (readable/writable registers, correct
  claim/complete semantics) but its `irq_o` is **not wired into
  `riscv_core.v`** — the core has no interrupt input or PC-vectoring logic
  yet (that's a separate, larger scope item; see architecture doc §6.2).
- `ndmreset_o` is tied off, unconnected to system reset (architecture doc
  §6.5).
- No execution-based debug: no `dcsr`/`dpc`, no debug ROM, no abstract
  commands/program buffer — standard OpenOCD `riscv halt` will not complete
  an interactive register-inspection session against this design, though
  its SBA-based memory read/write will work (architecture doc §6.1).

## Known Deviations from Spec

See [`references/riscv_single_phase3_architecture.md`](references/riscv_single_phase3_architecture.md#6-known-deviations-from-spec)
§6 for the full, authoritative list (halt-handshake simplification, PLIC
scope, `SBA_Master_Halt` derivation, `ndmreset_o`, and the toolchain
switch) — not duplicated here to avoid the two documents drifting apart.
