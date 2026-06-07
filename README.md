# RV32I Single-Cycle Processor

A single-cycle RISC-V (RV32I) processor implemented in Verilog, simulated with iVerilog. C programs are cross-compiled with `riscv64-unknown-elf-gcc` and run on the simulated hardware.

---

## Quick Start

```bash
# Run the default test (sum 1..10 = 55)
make

# Run a specific C file
make PROG=test1.c

# Run the full test suite
bash run_tests.sh

# Clean generated build artifacts
make clean
```

**Requirements:** `iverilog`, `vvp`, `riscv64-unknown-elf-gcc`, `python3`

---

## File Map

```
riscv_single/
│
│  ── Verilog source ──
├── riscv_top.v          Top-level module: wires all units together, PC logic, immediate decode
├── alu.v                Arithmetic Logic Unit
├── control_unit.v       Combinational control signal decoder
├── register_file.v      32 × 32-bit registers (x0 hardwired to 0)
├── instruction_mem.v    Read-only instruction memory (1024 words, loads program.hex)
├── data_mem.v           Read/write data memory + memory-mapped I/O at 0x8000
├── tb_riscv.v           Testbench: clocks the design, prints OUTPUT and register dump
│
│  ── Toolchain glue ──
├── start.S              Assembly startup: sets SP, zeros BSS, calls main, writes result to I/O
├── riscv.ld             Linker script: places .text at 0x0000, .data/.bss at 0x2000
├── hex_convert.py       Converts objcopy verilog output to $readmemh-compatible hex (one word/line)
├── Makefile             Build system (compile C → ELF → hex → simulate)
│
│  ── Test programs ──
├── sum.c                Default program: sum 1..10 using a while loop
├── test1.c  →  test9.c  Graduated test suite (see Test Suite section)
└── run_tests.sh         Runs all 9 tests in order, stops at first failure
```

---

## Memory Map

| Address range | Contents |
|---|---|
| `0x0000 – 0x0FFF` | Instruction memory (4 KB, 1024 × 32-bit words) |
| `0x2000 – 0x2FFF` | Data memory: `.data` and `.bss` sections |
| `0x3000` | Stack top (grows downward into data region) |
| `0x8000` | **Memory-mapped output register** — a `sw` here fires `io_valid` and prints the value |

---

## Architecture

### Single-cycle datapath

Every instruction completes in one clock cycle. The datapath is purely combinational between clock edges; only the PC and register file (and data memory on writes) are clocked.

```
        ┌──────────────────────────────────────────────────────────┐
        │                      riscv_top.v                         │
        │                                                          │
        │  ┌─────────┐   instr   ┌──────────────┐                 │
 clk ──►│  │  PC reg │──────────►│ instruction_ │                 │
        │  └─────────┘           │    mem.v     │                 │
        │       │                └──────────────┘                 │
        │  pc+4 │ branch_target       │ instruction[31:0]         │
        │       └──────────────┐      ▼                           │
        │                      │  ┌──────────────┐  opcode        │
        │                      │  │ field extract│─────────────►  │
        │                      │  │ + imm decode │  funct3/7      │
        │                      │  └──────────────┘  rs1,rs2,rd   │
        │                      │       │ imm                      │
        │  ┌──────────────┐    │       ▼                          │
        │  │ control_unit │◄───┼── opcode                         │
        │  │     .v       │    │  ┌──────────────┐                │
        │  └──────────────┘    │  │ register_    │                │
        │   reg_write│alu_op   │  │  file.v      │                │
        │   alu_src  │branch   │  └──────────────┘                │
        │   mem_r/w  │         │   read_data1 │ read_data2        │
        │            │         │              ▼                    │
        │            │         │  ┌──────────────┐                │
        │            └─────────┼─►│   alu.v      │─► alu_result  │
        │                      │  └──────────────┘                │
        │                      │              │                    │
        │                      │  ┌──────────────┐                │
        │                      │  │  data_mem.v  │◄─ mem_write   │
        │                      │  └──────────────┘                │
        │                      │              │ read_data          │
        │                      │  writeback mux                   │
        │                      └──────────────────────────────────┘
```

### Modules

#### `alu.v` — Arithmetic Logic Unit
Purely combinational. Takes two 32-bit operands and a 4-bit control code:

| `alu_ctrl` | Operation |
|---|---|
| `0000` | ADD |
| `0001` | SUB |
| `0010` | AND |
| `0011` | OR  |
| `0100` | XOR |
| `0101` | SLT (signed less-than → 0 or 1) |
| `0110` | SLL (shift left logical) |
| `0111` | SRL (shift right logical) |
| `1000` | SRA (shift right arithmetic) |

Also outputs `zero` (1 when result == 0), used by branch logic.

#### `control_unit.v` — Control Decoder
Reads the 7-bit opcode and drives all datapath control signals:

| Signal | Meaning |
|---|---|
| `reg_write` | Write result to register file |
| `alu_src` | ALU B-input: 0 = register, 1 = immediate |
| `mem_read` | Enable data memory read |
| `mem_write` | Enable data memory write |
| `mem_to_reg` | Writeback source: 0 = ALU, 1 = memory |
| `branch` | This instruction may change the PC |
| `alu_op[1:0]` | Hint to ALU control: `00`=ADD, `01`=SUB, `10`=use funct3/7 |

#### `register_file.v` — Registers
32 × 32-bit registers. `x0` always reads as 0. Reads are combinational; writes are clocked on the rising edge when `reg_write` is high.

#### `instruction_mem.v` — Instruction Memory
1024-word ROM. Loaded at simulation start from `program.hex` via `$readmemh`. Addressed by `pc[31:2]` (word-aligned).

#### `data_mem.v` — Data Memory + I/O
2048-word RAM covering addresses `0x2000`–`0x3FFC`. Addressed by `addr[12:2]` (maps data section at 0 and stack area at 1024). Reads are combinational; writes are clocked.

Special case: a write to address `0x8000` does not go to RAM — it fires `io_valid` for one cycle and latches the value in `io_out`. The testbench monitors `io_valid` and prints the value.

#### `riscv_top.v` — Top Level
Wires all modules together and handles:
- **Immediate decoding** — extracts I, S, B, J, U-type immediates from the instruction word
- **ALU control** — maps opcode + funct3 + funct7 to a 4-bit `alu_ctrl` code
- **Branch logic** — evaluates BEQ/BNE/BLT/BGE/BLTU/BGEU conditions using the ALU result
- **Writeback mux** — selects among `pc+4` (JAL/JALR), `pc+u_imm` (AUIPC), `u_imm` (LUI), memory read data, or ALU result
- **PC update** — selects `branch_target` or `pc+4` each cycle

---

## Toolchain Pipeline

```
  yourprog.c
  start.S       ──► riscv64-unknown-elf-gcc ──► program.elf
  riscv.ld

  program.elf   ──► objcopy -O verilog       ──► (byte-addressed hex)

  (byte hex)    ──► hex_convert.py           ──► program.hex
                    (strips @ tags,               (one 32-bit word
                     reassembles little-           per line)
                     endian words)

  program.hex   ──► iverilog + vvp           ──► OUTPUT: <value>
  *.v files
```

**Compiler flags:** `-march=rv32i -mabi=ilp32 -nostdlib -nostartfiles -T riscv.ld`

### Startup sequence (`start.S`)
1. `la sp, __stack_top` — sets stack pointer to `0x3000`
2. Zeroes the `.bss` section using a `BLT`-driven loop
3. `jal ra, main` — calls `main()`
4. `li t0, 0x8000; sw a0, 0(t0)` — writes the return value to the I/O register → triggers output

---

## Instruction Support

The processor implements the full integer base of RV32I sufficient for compiled C:

| Category | Instructions |
|---|---|
| Arithmetic | ADD, SUB, ADDI |
| Logical | AND, OR, XOR, ANDI, ORI, XORI |
| Shifts | SLL, SRL, SRA, SLLI, SRLI, SRAI |
| Compare | SLT, SLTI |
| Load/Store | LW, SW |
| Branches | BEQ, BNE, BLT, BGE, BLTU, BGEU |
| Jumps | JAL, JALR |
| Upper imm | LUI, AUIPC |

---

## Test Suite

Run with `bash run_tests.sh`. Tests are ordered by complexity — stop at first failure to isolate the broken feature.

| File | Tests | Expected |
|---|---|---|
| `test1.c` | Startup + JAL + I/O output | `42` |
| `test2.c` | Addition | `100` |
| `test3.c` | Subtraction | `7` |
| `test4.c` | While loop (BNE) | `55` |
| `test5.c` | Function call (JAL + JALR) | `30` |
| `test6.c` | Nested calls (stack save/restore) | `99` |
| `test7.c` | 100-iteration loop | `5050` |
| `test8.c` | For loop with `<=` (BGE) | `55` |
| `test9.c` | Fibonacci (function + stack + loop) | `89` |

### Failure diagnosis

| Symptom | Likely cause |
|---|---|
| No `OUTPUT` line at all | I/O store never reached — check startup (`lui`/`auipc` for `0x8000` address) |
| `OUTPUT: 0` always | LUI/AUIPC not working; t0 stays 0 so store hits address 0 |
| Tests 1–3 pass, test 4 fails | Branch logic wrong (BNE condition or ALU SUB not computing) |
| Tests 1–4 pass, test 5 fails | JALR broken or stack pointer not set up |
| Tests 1–5 pass, test 6 fails | S-type immediate wrong for stores, or shift instructions missing |
| Test 8 fails after others pass | BGE sign-bit logic wrong in branch conditions |
| Hits 100 K-cycle limit | Infinite loop — branch condition never triggers |

---

## Waveform Inspection

The testbench writes a VCD file on every run:

```bash
make PROG=test4.c
gtkwave riscv.vcd
```

Useful signals to watch: `uut.pc`, `uut.instruction`, `uut.alu_result`, `uut.branch_taken`, `uut.dmem.io_valid`, `uut.rf.registers[10]`.
