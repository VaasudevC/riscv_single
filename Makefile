## RISC-V Single-Cycle + AXI SoC — Makefile
# Legacy targets use riscv_top (no AXI).
# AXI targets use riscv_core + 3x3 crossbar.
#
# NOTE on axi-crossbar / axi-uart (iverilog, below): these targets predate
# the real JTAG DTM integration and still list jtag_dtm_stub.v. Since
# riscv_axi_system.v now instantiates the real jtag_dtm.v (which pulls in
# dm_pkg.sv/dm_csrs.sv/etc — SystemVerilog Icarus 11.0 cannot elaborate;
# see riscv_single_phase3_architecture.md's "Known Deviations" section),
# these two targets only work again if riscv_axi_system.v's jtag
# instantiation is reverted back to jtag_dtm_stub.v (that's the one
# rollback point). While the real DTM is in place, use the Verilator
# targets below instead (dtm-test, axi-crossbar-v, axi-uart-v).
PROG     ?= tests/sum.c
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

# ── Verilator-based SoC RTL list (real jtag_dtm.v + PLIC + two-tier bus) ───
VERILATOR_RTLS := dm_pkg.sv fifo_v3.sv dtm_glue_cells.sv dm_csrs.sv dm_sba.sv \
             dmi_jtag_tap.sv dmi_jtag.sv sba_axil_bridge.v jtag_dtm.v \
             alu.v register_file.v control_unit.v riscv_core.v \
             axi_if_bridge.v axi_master_bridge.v uart_axil.v plic.v \
             riscv_axi_system.v axil_crossbar_wrap_3x3.v axil_crossbar_wrap_1x2.v \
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
VERILATOR_FLAGS := -Wno-fatal -Wno-TIMESCALEMOD -Wno-WIDTH -Wno-UNUSED \
             -Wno-PINCONNECTEMPTY -Wno-LITENDIAN -Wno-CASEINCOMPLETE \
             -Wno-UNOPTFLAT -Wno-style -Wno-PINMISSING

.DEFAULT_GOAL := help
.PHONY: all help run sim axi-crossbar axi-uart axi-crossbar-v axi-uart-v dtm-test clean

# ── Legacy: single-cycle riscv_top ──────────────────────────────────────────
help:
	@echo "Legacy (no AXI):"
	@echo "  make [PROG=yourfile.c] all   — compile C + simulate with riscv_top"
	@echo "AXI SoC (3x3 crossbar, iverilog — only works with jtag_dtm_stub.v reinstated):"
	@echo "  make axi-crossbar            — run 3x3 integration test (tb_riscv_axi_system)"
	@echo "  make axi-uart                — compile UART.C + run UART TX test (tb_uart_axi)"
	@echo "Two-tier AXI SoC + real JTAG DTM (Verilator, current head):"
	@echo "  make axi-crossbar-v          — IF/MEM regression against the two-tier system"
	@echo "  make axi-uart-v              — UART TX regression against the two-tier system"
	@echo "  make dtm-test                — jtag_dtm.v proof test: TAP->DMI->halt, SBA->AXI"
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

uart_program.hex: tests/UART.C $(ASM) riscv_axi.ld hex_convert.py
	@echo "Compiling UART.C for AXI SoC..."
	riscv64-unknown-elf-gcc -march=rv32im -mabi=ilp32 -nostdlib -nostartfiles \
	    -T riscv_axi.ld -o uart_program.elf $(ASM) tests/UART.C
	riscv64-unknown-elf-objcopy -O verilog uart_program.elf /tmp/uart_temp.hex
	python3 hex_convert.py < /tmp/uart_temp.hex > uart_program.hex
	rm -f /tmp/uart_temp.hex uart_program.elf
	@echo "Generated uart_program.hex ($$(wc -l < uart_program.hex) words)"

# ── Verilator: two-tier SoC regressions + JTAG DTM proof test ────────────────
# Clock is driven from C++ (sim_*.cpp), not Verilog @(posedge clk) — see
# architecture doc's "Known Deviations" section for why.
axi-crossbar-v:
	rm -rf obj_dir_axi; mkdir -p obj_dir_axi
	verilator --cc $(VERILATOR_FLAGS) --top-module riscv_axi_system \
	    -Mdir obj_dir_axi --exe ../sim_axi_regress.cpp $(VERILATOR_RTLS)
	$(MAKE) -C obj_dir_axi -f Vriscv_axi_system.mk
	obj_dir_axi/Vriscv_axi_system

axi-uart-v:
	rm -rf obj_dir_uart; mkdir -p obj_dir_uart
	verilator --cc $(VERILATOR_FLAGS) --top-module riscv_axi_system \
	    -Mdir obj_dir_uart --exe ../sim_uart_regress.cpp $(VERILATOR_RTLS)
	$(MAKE) -C obj_dir_uart -f Vriscv_axi_system.mk
	cp uart_program.hex obj_dir_uart/
	obj_dir_uart/Vriscv_axi_system

dtm-test:
	rm -rf obj_dir_jtag; mkdir -p obj_dir_jtag
	verilator --cc $(VERILATOR_FLAGS) --top-module tb_jtag_dtm \
	    -Mdir obj_dir_jtag --exe ../sim_jtag_dtm.cpp \
	    dm_pkg.sv fifo_v3.sv dtm_glue_cells.sv dm_csrs.sv dm_sba.sv \
	    dmi_jtag_tap.sv dmi_jtag.sv sba_axil_bridge.v jtag_dtm.v tb_jtag_dtm.v
	$(MAKE) -C obj_dir_jtag -f Vtb_jtag_dtm.mk
	obj_dir_jtag/Vtb_jtag_dtm

# ── Clean ─────────────────────────────────────────────────────────────────────
clean:
	rm -f program.hex program.elf uart_program.hex uart_program.elf \
	      riscv_sim riscv_axi_tb riscv_axi_tb_3x3 riscv_uart_tb \
	      *.vcd /tmp/temp.hex /tmp/uart_temp.hex
	rm -rf obj_dir_axi obj_dir_uart obj_dir_jtag
