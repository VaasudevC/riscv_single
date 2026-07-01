## RISC-V Single-Cycle + AXI SoC — Makefile
# Legacy targets use riscv_top (no AXI).
# AXI targets use riscv_core + 3x3 crossbar.
PROG     ?= sum.c
ASM      := start.S
AXI_RTLS := alu.v register_file.v control_unit.v riscv_core.v \
             axi_if_bridge.v axi_master_bridge.v jtag_dtm_stub.v \
             uart_axil.v riscv_axi_system.v axil_crossbar_wrap_3x3.v \
             external/verilog-axi/rtl/axil_crossbar.v \
             external/verilog-axi/rtl/axil_crossbar_wr.v \
             external/verilog-axi/rtl/axil_crossbar_rd.v \
             external/verilog-axi/rtl/axil_crossbar_addr.v \
             external/verilog-axi/rtl/axil_register_wr.v \
             external/verilog-axi/rtl/axil_register_rd.v \
             external/verilog-axi/rtl/arbiter.v \
             external/verilog-axi/rtl/priority_encoder.v \
             external/verilog-axi/rtl/axil_ram.v \
             external/verilog-uart/rtl/uart.v \
             external/verilog-uart/rtl/uart_tx.v \
             external/verilog-uart/rtl/uart_rx.v \
             instruction_mem.v

.DEFAULT_GOAL := help
.PHONY: all help run sim axi-crossbar axi-uart clean

# ── Legacy: single-cycle riscv_top ──────────────────────────────────────────
help:
	@echo "Legacy (no AXI):"
	@echo "  make [PROG=yourfile.c] all   — compile C + simulate with riscv_top"
	@echo "AXI SoC (3x3 crossbar):"
	@echo "  make axi-crossbar            — run 3x3 integration test (tb_riscv_axi_system)"
	@echo "  make axi-uart                — compile UART.C + run UART TX test (tb_uart_axi)"
	@echo "  make clean                   — remove generated files"

all run sim: program.hex
	iverilog -o riscv_sim alu.v register_file.v instruction_mem.v \
	    data_mem.v control_unit.v riscv_top.v tb_riscv.v -g2001
	vvp riscv_sim

program.hex: $(PROG) $(ASM) riscv.ld hex_convert.py
	@echo "Compiling $(PROG) for legacy ROM..."
	riscv64-unknown-elf-gcc -march=rv32im -mabi=ilp32 -nostdlib -nostartfiles \
	    -T riscv.ld -o program.elf $(ASM) $(PROG)
	riscv64-unknown-elf-objcopy -O verilog program.elf /tmp/temp.hex
	python3 hex_convert.py < /tmp/temp.hex > program.hex
	rm -f /tmp/temp.hex program.elf
	@echo "Generated program.hex ($$(wc -l < program.hex) words)"

# ── AXI 3x3 integration test ─────────────────────────────────────────────────
axi-crossbar:
	iverilog -o riscv_axi_tb_3x3 tb_riscv_axi_system.v $(AXI_RTLS) -g2001
	vvp riscv_axi_tb_3x3

# ── AXI UART test (compile UART.C → uart_program.hex, then simulate) ─────────
axi-uart: uart_program.hex
	iverilog -o riscv_uart_tb tb_uart_axi.v $(AXI_RTLS) -g2001
	vvp riscv_uart_tb

uart_program.hex: UART.C $(ASM) riscv_axi.ld hex_convert.py
	@echo "Compiling UART.C for AXI SoC..."
	riscv64-unknown-elf-gcc -march=rv32im -mabi=ilp32 -nostdlib -nostartfiles \
	    -T riscv_axi.ld -o uart_program.elf $(ASM) UART.C
	riscv64-unknown-elf-objcopy -O verilog uart_program.elf /tmp/uart_temp.hex
	python3 hex_convert.py < /tmp/uart_temp.hex > uart_program.hex
	rm -f /tmp/uart_temp.hex uart_program.elf
	@echo "Generated uart_program.hex ($$(wc -l < uart_program.hex) words)"

# ── Clean ─────────────────────────────────────────────────────────────────────
clean:
	rm -f program.hex program.elf uart_program.hex uart_program.elf \
	      riscv_sim riscv_axi_tb riscv_axi_tb_3x3 riscv_uart_tb \
	      *.vcd /tmp/temp.hex /tmp/uart_temp.hex
