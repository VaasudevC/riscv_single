# RV32I Single-Cycle Processor (Phase 1)

A single-cycle RISC-V (RV32I) processor implemented in Verilog, simulated
with Icarus Verilog (`iverilog`/`vvp`). C programs are cross-compiled with
`riscv64-unknown-elf-gcc` and run on the simulated hardware.

This document is written to be sufficient, on its own, to redraw
`riscv_top.v`'s datapath and reconstruct every control signal from
scratch — every opcode, every control-signal truth table row, every
address computation, and every module's exact combinational/sequential
behavior is given below as it exists in the actual RTL, not summarized.
For the later AXI-bus/JTAG/PLIC phases built on top of this core, see
[`README_p2.md`](README_p2.md), [`README_p3.md`](README_p3.md) and [`README_p4.md`](README_p4.md) (Phase 4: AXI4-Lite MAC accelerator + quantised-MNIST inference).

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

**Known current gap:** `instruction_mem.v`'s `$readmemh("program.hex", mem)`
call is commented out as of the Phase 3 JTAG work (real/FPGA boot is meant
to load programs over JTAG, not a simulation-only file read — see
`README_p3.md`). `riscv_top.v` has no JTAG path of its own, so `make`/`make
run`/`make sim` against this legacy core currently boot with **all-zero,
uninitialized instruction memory** until a loading path is restored for it.
This is a tracked, deliberate gap, not a regression to silently work around.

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
├── instruction_mem.v    Read-only instruction memory (1024 words; $readmemh currently disabled, see above)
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
| `0x0000 – 0x0FFF` | Instruction memory (4 KB, 1024 × 32-bit words), word-addressed via `addr[31:2]` |
| `0x2000 – 0x2FFC` | Data memory `.data`/`.bss` region (words 0–511 of `data_mem`'s 2048-word array) |
| `0x3000 – 0x3FFC` | Stack region (words 1024–2047 of the same array; stack top initialized to `0x3000` and grows *downward*, i.e. toward lower addresses/lower word indices) |
| `0x8000` | **Memory-mapped output register** — a `sw` here does not touch RAM at all; it fires `io_valid` for one cycle and latches the value in `io_out` (see `data_mem.v` below) |

Note the address-space gap: `0x1000`–`0x1FFF` is unmapped (neither IMEM nor
DMEM decodes it), and `data_mem.v`'s own indexing (`addr[12:2]`) means any
address whose bits `[12:2]` alias `0x2000`'s or `0x3000`'s range will hit
the same underlying word regardless of bits above `[12]` — i.e. `data_mem`
does not itself validate the high address bits at all; only `riscv.ld`'s
placement and disciplined software keep `0x2000`/`0x3000` from colliding
with anything else in practice.

---

## Architecture

### Single-cycle datapath

Every instruction completes in one clock cycle. The datapath is purely
combinational between clock edges; only the PC and register file (and
data memory on writes) are clocked.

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

### Instruction field extraction (exact bit ranges, from `riscv_top.v`)

```verilog
wire [6:0]  opcode  = instruction[6:0];
wire [4:0]  rd      = instruction[11:7];
wire [2:0]  funct3  = instruction[14:12];
wire [4:0]  rs1     = instruction[19:15];
wire [4:0]  rs2     = instruction[24:20];
wire [6:0]  funct7  = instruction[31:25];
```

### Immediate decode (exact bit ranges, from `riscv_top.v`)

| Type | Formula |
|---|---|
| I-type | `{{20{instr[31]}}, instr[31:20]}` |
| S-type | `{{20{instr[31]}}, instr[31:25], instr[11:7]}` |
| B-type | `{{20{instr[31]}}, instr[7], instr[30:25], instr[11:8], 1'b0}` (note: bit 0 forced to 0 — branch offsets are always even) |
| J-type | `{{12{instr[31]}}, instr[19:12], instr[20], instr[30:21]}` — **this field is later left-shifted by 1** at its use site (`pc + {j_imm[30:0], 1'b0}`), which is how JAL's true 21-bit signed, 2-byte-aligned offset is reconstructed |
| U-type | `{instr[31:12], 12'b0}` |

### Modules

#### `alu.v` — Arithmetic Logic Unit

Purely combinational. Takes two 32-bit operands and a 4-bit control code.
Encodings `0000`–`1000` are the RV32I base; `1001`–`1100` are this core's
**M-extension** additions (multiply/divide), not selected by
`control_unit.v` at all — see the ALU-control derivation note below for
how `riscv_top.v` itself decides when to use them.

| `alu_ctrl` | Operation | Exact RTL |
|---|---|---|
| `0000` | ADD | `a + b` |
| `0001` | SUB | `a - b` |
| `0010` | AND | `a & b` |
| `0011` | OR  | `a \| b` |
| `0100` | XOR | `a ^ b` |
| `0101` | SLT (signed less-than) | `($signed(a) < $signed(b)) ? 1 : 0` |
| `0110` | SLL | `a << b[4:0]` |
| `0111` | SRL (logical) | `a >> b[4:0]` |
| `1000` | SRA (arithmetic) | `$signed(a) >>> b[4:0]` |
| `1001` | MUL | `a * b` (low 32 bits) |
| `1010` | MULH | `($signed(a) * $signed(b)) >> 32` (upper 32 bits, **signed × signed only** — there is no MULHU/MULHSU variant in this ALU) |
| `1011` | DIV (signed) | `(b == 0) ? 32'hFFFFFFFF : $signed(a) / $signed(b)` — division by zero returns all-ones (`-1`), matching the RISC-V spec's defined DIV-by-zero behavior |
| `1100` | REM (signed) | `(b == 0) ? a : $signed(a) % $signed(b)` — division by zero returns the dividend unchanged, also per spec |
| (other) | `default: result = 32'b0` |

`zero = (result == 32'b0)`, combinational, feeds the branch-condition logic below.

#### `control_unit.v` — Control Decoder

Pure combinational `case` on the 7-bit opcode. Every signal defaults to 0
(`alu_op` to `2'b00`) before the case statement, so any unrecognized
opcode is a safe no-op (no register write, no memory access, no branch).

| Opcode (binary) | Mnemonic class | `reg_write` | `alu_src` | `mem_read` | `mem_write` | `mem_to_reg` | `branch` | `alu_op` |
|---|---|---|---|---|---|---|---|---|
| `0110011` (R_TYPE) | ADD/SUB/AND/OR/XOR/SLT/SLL/SRL/SRA, **and M-extension MUL/MULH/DIV/REM** | 1 | 0 (reg) | 0 | 0 | 0 | 0 | `10` |
| `0010011` (I_TYPE) | ADDI/ANDI/ORI/XORI/SLTI/SLLI/SRLI/SRAI | 1 | 1 (imm) | 0 | 0 | 0 | 0 | `10` |
| `0000011` (LOAD) | LW | 1 | 1 | 1 | 0 | 1 | 0 | `00` (plain ADD for the effective address) |
| `0100011` (STORE) | SW | 0 | 1 | 0 | 1 | — | 0 | `00` |
| `1100011` (BRANCH) | BEQ/BNE/BLT/BGE/BLTU/BGEU | 0 | 0 | 0 | 0 | — | 1 | `01` (SUB, for the comparison) |
| `1101111` (JAL) | JAL | 1 | 1 | 0 | 0 | 0 | 1 | `00` (PC + immediate) |
| `1100111` (JALR) | JALR | 1 | 1 | 0 | 0 | 0 | 1 | `00` (rs1 + immediate) |
| `0110111` (LUI) | LUI | 1 | — | 0 | 0 | — | 0 | `00` (writeback handled entirely outside the ALU, see below) |
| `0010111` (AUIPC) | AUIPC | 1 | — | 0 | 0 | — | 0 | `00` |
| anything else | — | 0 | 0 | 0 | 0 | 0 | 0 | `00` |

**`alu_op` is only a coarse hint**, not the final ALU control code — the
real 4-bit `alu_ctrl` is computed *inside* `riscv_top.v` (not
`control_unit.v`) from `alu_op` plus `funct3`/`funct7`:

```verilog
wire is_r_type = (opcode == 7'b0110011);
wire is_sub    = is_r_type && (funct7[5] == 1'b1) && (funct3 == 3'b000);
wire is_sra    = (funct7[5] == 1'b1) && (funct3 == 3'b101);
wire is_m_type = (funct7 == 7'b0000001) && is_r_type;   // RV32M encoding
assign alu_ctrl =
    (alu_op == 2'b00) ? 4'b0000 :                         // ADD (LOAD/STORE/JAL/JALR/AUIPC address math)
    (alu_op == 2'b01) ? 4'b0001 :                         // SUB (BRANCH comparison)
    (is_m_type && funct3==3'b000) ? 4'b1001 :             // MUL
    (is_m_type && funct3==3'b001) ? 4'b1010 :             // MULH
    (is_m_type && funct3==3'b100) ? 4'b1011 :             // DIV
    (is_m_type && funct3==3'b110) ? 4'b1100 :             // REM
    (funct3 == 3'b000 && is_sub)  ? 4'b0001 :             // SUB (R-type only)
    (funct3 == 3'b000)            ? 4'b0000 :             // ADD / ADDI
    (funct3 == 3'b001)            ? 4'b0110 :             // SLL / SLLI
    (funct3 == 3'b010)            ? 4'b0101 :             // SLT / SLTI
    (funct3 == 3'b100)            ? 4'b0100 :             // XOR / XORI
    (funct3 == 3'b101 && is_sra)  ? 4'b1000 :             // SRA / SRAI
    (funct3 == 3'b101)            ? 4'b0111 :             // SRL / SRLI
    (funct3 == 3'b110)            ? 4'b0011 :             // OR  / ORI
    (funct3 == 3'b111)            ? 4'b0010 :             // AND / ANDI
    4'b0000;
```

This means: **the RV32M instructions (MUL/MULH/DIV/REM) are only reachable
via `funct7 == 0000001` on an R-type opcode** — `control_unit.v` treats
them identically to any other R-type instruction (`alu_op = 10`); the
actual MUL/DIV selection happens entirely in this `alu_ctrl` mux based on
`funct7`/`funct3`, invisible to `control_unit.v` itself. Anyone
reverse-engineering just `control_unit.v` in isolation would incorrectly
conclude this core has no M-extension — the M-extension logic lives here,
in `riscv_top.v`'s own combinational cloud.

#### `register_file.v` — Registers

32 × 32-bit registers, `reg [31:0] registers [31:0]`. All initialized to 0
at simulation start (an `initial` block, not a synthesizable reset — this
core has no runtime register-file reset).

```verilog
assign read_data1 = (rs1 == 5'b0) ? 32'b0 : registers[rs1];
assign read_data2 = (rs2 == 5'b0) ? 32'b0 : registers[rs2];
always @(posedge clk)
    if (reg_write && rd != 5'b0) registers[rd] <= write_data;
```

Reads are purely combinational (no clock edge involved) and **explicitly
special-case `x0`** on the read side, not just relying on x0 always being
0 in storage — even if something in error wrote a nonzero value to
`registers[0]`, reads of `rs1==0`/`rs2==0` still see 0. Writes are gated
identically: `rd != 0` is checked in hardware, so a write to `x0` (e.g.
`lw x0, ...` used purely for its memory side effect — see `README_p3.md`'s
interrupt-vector discussion for exactly this pattern) is guaranteed to be
architecturally invisible regardless of `reg_write`'s value.

#### `instruction_mem.v` — Instruction Memory

1024-word ROM, `reg [31:0] mem [1023:0]`, addressed by `addr[31:2]`
(word-aligned — the low 2 address bits are ignored, matching every load-
aligned RV32I fetch). Its `$readmemh("program.hex", mem)` load is
currently commented out (see "Known current gap" above); the read path
itself is unconditional: `assign instruction = mem[addr[31:2]];`.

#### `data_mem.v` — Data Memory + I/O

2048-word RAM, `reg [31:0] mem [2047:0]`, addressed by `addr[12:2]` — this
folds addresses `0x2000` and `0x3000` onto word indices `0` and `1024`
respectively (see the Memory Map section above for the full implication).
Reads are combinational and **unconditional on address** — `mem_read`
gates whether the result is meaningful, but there is no address-range
check at all; reading `addr[12:2]` for any address (including the special
`0x8000` I/O address) just returns whatever is stored at that folded
index, which is meaningless for `0x8000` since nothing is ever written
there in RAM (all `0x8000` writes are intercepted before reaching `mem[]`,
see below) — reads of `0x8000` are simply not a supported operation in
this design (no software in this repo does one).

Writes are clocked and check address equality against the I/O register
**before** falling through to a normal RAM write:

```verilog
always @(posedge clk) begin
    io_valid <= 1'b0;                    // pulses low every cycle by default
    if (mem_write) begin
        if (addr == 32'h00008000) begin
            io_out   <= write_data;
            io_valid <= 1'b1;            // one-cycle pulse, watched by tb_riscv.v
        end else begin
            mem[addr[12:2]] <= write_data;
        end
    end
end
```

#### `riscv_top.v` — Top Level

Wires all modules together and additionally owns (i.e. these are **not**
inside any submodule):
- Instruction field extraction and immediate decode (tables above).
- The RV32M `alu_ctrl` derivation (see control_unit.v section above).
- **Branch condition evaluation** — six independent conditions, all
  derived from the single `alu.v` SUB result computed when `alu_op=01`:
  ```verilog
  wire beq_cond  = (funct3 == 3'b000) && (zero == 1'b1);
  wire bne_cond  = (funct3 == 3'b001) && (zero == 1'b0);
  wire blt_cond  = (funct3 == 3'b100) && (alu_result[31] == 1'b1);
  wire bge_cond  = (funct3 == 3'b101) && (alu_result[31] == 1'b0);
  wire bltu_cond = (funct3 == 3'b110) && (alu_result[31] == 1'b1);
  wire bgeu_cond = (funct3 == 3'b111) && (alu_result[31] == 1'b0);
  ```
  **Important quirk to know when reverse-engineering this core:** BLTU and
  BGEU reuse the *signed*-subtraction sign bit (`alu_result[31]`, from
  `alu_ctrl=0001` SUB) exactly like BLT/BGE — there is no true unsigned
  comparison path in this ALU. This is only correct for inputs where the
  sign bit of `(a-b)` happens to agree with the true unsigned
  less-than relationship, which is **not generally true across the full
  32-bit unsigned range** (it fails whenever `a` and `b` have different
  sign bits as *signed* numbers, i.e. one is `>= 0x80000000` and the other
  isn't). None of this repo's test programs exercise BLTU/BGEU with
  operands that would expose this, so it has never been caught by the
  existing test suite — a real latent bug, documented here rather than
  fixed, since fixing it is out of scope for this pass.
- **Branch-taken decision**:
  ```verilog
  assign branch_taken =
      (opcode == 7'b1101111) ? 1'b1 :                                    // JAL: always taken
      (opcode == 7'b1100111) ? 1'b1 :                                    // JALR: always taken
      (opcode == 7'b1100011 && (beq_cond|bne_cond|blt_cond|bge_cond|bltu_cond|bgeu_cond)) ? 1'b1 :
      1'b0;
  ```
- **Branch target computation**:
  ```verilog
  assign branch_target =
      (opcode == 7'b1100111) ? ((read_data1 + i_imm) & ~32'h1) :  // JALR: clear LSB per spec
      (opcode == 7'b1101111) ? (pc + {j_imm[30:0], 1'b0}) :       // JAL
      (pc + b_imm);                                               // conditional branches
  ```
- **Writeback mux** — selects the value that actually gets written to `rd`:
  ```verilog
  wire [31:0] mem_data = mem_to_reg ? mem_read_data : alu_result;
  assign write_back_data = is_jal_jalr ? pc_plus_4 :
                           is_auipc    ? (pc + u_imm) :
                           is_lui      ? u_imm :
                           mem_data;
  ```
  Note `is_jal_jalr`/`is_auipc`/`is_lui` are derived straight from
  `opcode`, entirely independent of `control_unit.v`'s signals — LUI/AUIPC
  need no ALU involvement at all for their result value (only `reg_write`
  from `control_unit.v` matters for them).
- **PC update** (the only sequential logic besides the register file and
  data memory):
  ```verilog
  always @(posedge clk or posedge reset) begin
      if (reset) pc <= 32'b0;
      else       pc <= (branch && branch_taken) ? branch_target : pc_plus_4;
  end
  ```
  Reset is asynchronous (`posedge reset` in the sensitivity list) and
  drives PC straight to `0x0`, which is also where `riscv.ld` places
  `_start`.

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
(note: `-march=rv32i`, *not* `rv32im` — the ALU's M-extension opcodes
exist in hardware but this Phase 1 toolchain invocation never emits them;
Phase 2/3's `-march=rv32im` does, see `README_p2.md`).

### Startup sequence (`start.S`)
1. `la sp, __stack_top` — sets stack pointer to `0x3000`
2. Zeroes the `.bss` section using a `BLT`-driven loop
3. `jal ra, main` — calls `main()`
4. `li t0, 0x8000; sw a0, 0(t0)` — writes the return value to the I/O register → triggers output

---

## Instruction Support

The processor implements the full integer base of RV32I sufficient for
compiled C, plus M-extension multiply/divide in the ALU (reachable only
via R-type `funct7=0000001` encodings, whether or not the C compiler was
actually invoked with `-march=rv32im` to emit them):

| Category | Instructions |
|---|---|
| Arithmetic | ADD, SUB, ADDI |
| Logical | AND, OR, XOR, ANDI, ORI, XORI |
| Shifts | SLL, SRL, SRA, SLLI, SRLI, SRAI |
| Compare | SLT, SLTI |
| Load/Store | LW, SW |
| Branches | BEQ, BNE, BLT, BGE, BLTU, BGEU (see the BLTU/BGEU sign-bit caveat above) |
| Jumps | JAL, JALR |
| Upper imm | LUI, AUIPC |
| M-extension (ALU-level only) | MUL, MULH, DIV, REM |

**Not implemented anywhere in this core:** LB/LH/LBU/LHU/SB/SH (only
word-granular LW/SW — byte/halfword load-store is a Phase 2 addition, see
`README_p2.md`), any CSR instructions, FENCE, ECALL/EBREAK, and (in this
Phase 1 core specifically) any interrupt/exception mechanism at all —
`riscv_core.v`'s interrupt-vectoring ports (Phase 3) are mirrored onto
`riscv_top.v` too; see `README_p3.md`.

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
