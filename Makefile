# RISC-V Single-Cycle Simulator Makefile
# Usage: make PROG=yourprogram.c
PROG ?= sum.c
ASM_SOURCES := start.S

.DEFAULT_GOAL := all

.PHONY: all clean help run sim

help:
	@echo "Usage: make [PROG=yourprogram.c] [target]"
	@echo "Targets: all, run, sim, clean"

all: program.hex
	iverilog -o riscv_sim alu.v register_file.v instruction_mem.v data_mem.v control_unit.v riscv_top.v tb_riscv.v
	vvp riscv_sim

run sim: program.hex
	iverilog -o riscv_sim alu.v register_file.v instruction_mem.v data_mem.v control_unit.v riscv_top.v tb_riscv.v
	vvp riscv_sim

program.hex: $(PROG) $(ASM_SOURCES) riscv.ld hex_convert.py
	@echo "Compiling $(PROG)..."
	riscv64-unknown-elf-gcc -march=rv32i -mabi=ilp32 -nostdlib -nostartfiles \
	    -T riscv.ld -o program.elf $(ASM_SOURCES) $(PROG)
	riscv64-unknown-elf-objcopy -O verilog program.elf /tmp/temp.hex
	python3 hex_convert.py < /tmp/temp.hex > program.hex
	rm -f /tmp/temp.hex
	@echo "Generated program.hex ($$(wc -l < program.hex) words)"

clean:
	rm -f program.elf program.bin program.hex riscv_sim riscv.vcd
