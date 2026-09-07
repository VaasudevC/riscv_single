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
# Phase 4 — MAC accelerator RTL (mac_accel.v is the AXI4-Lite wrapper and
# the only module riscv_axi_system.v instantiates; the other two are its
# datapath).  Tier 1 is now the 3x4 crossbar wrapper (m03 = mac_accel).
MAC_RTLS := mac_pe.v mac_array.v mac_accel.v
SEED     ?= 1
ITERS    ?= 60
AXI_RTLS := alu.v register_file.v control_unit.v riscv_core.v \
             axi_if_bridge.v axi_master_bridge.v jtag_dtm_stub.v \
             uart_axil.v riscv_axi_system.v axil_crossbar_wrap_3x4.v \
             $(MAC_RTLS) \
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
             riscv_axi_system.v axil_crossbar_wrap_3x4.v axil_crossbar_wrap_1x2.v \
             $(MAC_RTLS) \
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
.PHONY: all help run sim axi-crossbar axi-uart axi-crossbar-v axi-uart-v dtm-test debug-sim clean \
        mac-lint mac-test-v mac-soc-v mnist-weights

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
	@echo "OpenOCD/GDB toolchain (real JTAG load+halt+resume, not $$readmemh):"
	@echo "  make debug-sim               — compile uart_program.elf, launch the"
	@echo "                                 remote_bitbang Verilator bridge on :9824"
	@echo "                                 (blocks waiting for OpenOCD to connect)"
	@echo "  ./test_openocd_flow.sh       — full automated pipeline: sim + OpenOCD +"
	@echo "                                 GDB load/run, checks for UART output"
	@echo "  ./test_interrupt_flow.sh     — same pipeline, but with interrupt_test.elf:"
	@echo "                                 proves the PLIC->core ISR vectoring path"
	@echo "                                 (architecture doc Sec 6.7) over real JTAG"
	@echo "Phase 4 — MAC accelerator (Verilator):"
	@echo "  make mac-lint                — verilator -Wall lint of mac_pe/mac_array/mac_accel"
	@echo "  make mac-test-v [SEED=n] [ITERS=n]"
	@echo "                               — standalone constrained-random AXI test of mac_accel"
	@echo "                                 (sim_mac_accel.cpp: scoreboard vs mac_ref.h + coverage)"
	@echo "  make mac-soc-v               — full SoC: RISC-V runs tests/mnist_accel.c (driver +"
	@echo "                                 HW-vs-SW MNIST benchmark), output checked vs golden"
	@echo "  make mnist-weights           — retrain/requantise tests/mnist_weights.h (needs numpy)"
	@echo "  make clean                   — remove generated files"

all run sim: program.hex
	iverilog -o riscv_sim alu.v register_file.v instruction_mem.v \
	    data_mem.v control_unit.v riscv_top.v tb_riscv.v -g2001
	vvp riscv_sim

program.elf: $(PROG) $(ASM) riscv.ld
	@echo "Compiling $(PROG) for legacy ROM..."
	riscv64-unknown-elf-gcc -march=rv32im -mabi=ilp32 -nostdlib -nostartfiles \
	    -T riscv.ld -o program.elf $(ASM) $(PROG)

# program.elf is kept (not deleted after conversion) so it can be handed to
# OpenOCD/GDB for JTAG loading instead of $readmemh — see openocd.cfg.
program.hex: program.elf hex_convert.py
	riscv64-unknown-elf-objcopy -O verilog program.elf /tmp/temp.hex
	python3 hex_convert.py < /tmp/temp.hex > program.hex
	rm -f /tmp/temp.hex
	@echo "Generated program.hex ($$(wc -l < program.hex) words)"

# ── AXI 3x3 integration test ─────────────────────────────────────────────────
axi-crossbar:
	iverilog -o riscv_axi_tb_3x3 tb_riscv_axi_system.v $(AXI_RTLS) -g2001
	vvp riscv_axi_tb_3x3

# ── AXI UART test (compile UART.C → uart_program.hex, then simulate) ─────────
axi-uart: uart_program.hex
	iverilog -o riscv_uart_tb tb_uart_axi.v $(AXI_RTLS) -g2001
	vvp riscv_uart_tb

uart_program.elf: tests/UART.C $(ASM) riscv_axi.ld
	@echo "Compiling UART.C for AXI SoC..."
	riscv64-unknown-elf-gcc -march=rv32im -mabi=ilp32 -nostdlib -nostartfiles \
	    -T riscv_axi.ld -o uart_program.elf $(ASM) tests/UART.C

# uart_program.elf is kept (not deleted after conversion) — it's what
# test_openocd_flow.sh/load_elf.gdb hand to GDB for JTAG loading.
uart_program.hex: uart_program.elf hex_convert.py
	riscv64-unknown-elf-objcopy -O verilog uart_program.elf /tmp/uart_temp.hex
	python3 hex_convert.py < /tmp/uart_temp.hex > uart_program.hex
	rm -f /tmp/uart_temp.hex
	@echo "Generated uart_program.hex ($$(wc -l < uart_program.hex) words)"

# interrupt_test.elf is fully self-contained (its own _start, no start.S/
# $(ASM) dependency) because its ISR at the fixed 0x40 vector needs exact,
# hand-placed control over which registers hold what and exactly which
# byte offset each instruction lands at (see tests/interrupt_test.S's
# header) — letting a C compiler choose registers/reorder code around that
# fixed address would be fragile. test_interrupt_flow.sh/load_interrupt.gdb
# hand this straight to GDB for JTAG loading, same as uart_program.elf.
interrupt_test.elf: tests/interrupt_test.S riscv_axi.ld
	@echo "Compiling interrupt_test.S for AXI SoC (PLIC/ISR vectoring test)..."
	riscv64-unknown-elf-gcc -march=rv32im -mabi=ilp32 -nostdlib -nostartfiles \
	    -T riscv_axi.ld -o interrupt_test.elf tests/interrupt_test.S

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

# ── OpenOCD/GDB toolchain: real JTAG load, not backdoor/$readmemh ────────────
# sim_openocd_bridge.cpp wraps the full two-tier riscv_axi_system (unlike
# sim_jtag_dtm.cpp's fake-AXI-slave proof harness) with a remote_bitbang TCP
# listener, so OpenOCD drives the real TAP -> DMI -> SBA -> AXI4-Lite path
# end to end. uart_program.elf (not the .hex) is what gets loaded, over JTAG.
# Built as a file target (not .PHONY) so test_openocd_flow.sh can build it
# without also launching it (the binary blocks waiting for OpenOCD to
# connect, so it needs to be started in the background separately).
obj_dir_dbg/Vriscv_axi_system: uart_program.elf sim_openocd_bridge.cpp $(VERILATOR_RTLS)
	rm -rf obj_dir_dbg; mkdir -p obj_dir_dbg
	verilator --cc $(VERILATOR_FLAGS) --top-module riscv_axi_system \
	    -Mdir obj_dir_dbg --exe ../sim_openocd_bridge.cpp $(VERILATOR_RTLS)
	$(MAKE) -C obj_dir_dbg -f Vriscv_axi_system.mk

debug-sim: obj_dir_dbg/Vriscv_axi_system
	@echo "Starting Verilator sim — remote_bitbang listening on localhost:9824 ..."
	obj_dir_dbg/Vriscv_axi_system

# ── Phase 4: MAC accelerator ─────────────────────────────────────────────────
mac-lint:
	verilator --lint-only -Wall -Wno-DECLFILENAME -Wno-UNUSED -Wno-PINCONNECTEMPTY \
	    --top-module mac_accel $(MAC_RTLS)
	@echo "mac-lint: clean"

# Standalone DUT = mac_accel only; the C++ harness is the AXI master.
mac-test-v:
	rm -rf obj_dir_mac; mkdir -p obj_dir_mac
	verilator --cc $(VERILATOR_FLAGS) -O2 --top-module mac_accel \
	    -Mdir obj_dir_mac --exe ../sim_mac_accel.cpp -CFLAGS "-I.. -O2" $(MAC_RTLS)
	$(MAKE) -C obj_dir_mac -f Vmac_accel.mk
	obj_dir_mac/Vmac_accel +seed=$(SEED) +iters=$(ITERS)

# Driver program: -O2 so the pure-software MAC loop it benchmarks against
# is a fair baseline, not an unoptimised one.
mnist_accel.elf: tests/mnist_accel.c tests/mac_accel.h tests/mnist_weights.h $(ASM) riscv_axi.ld
	@echo "Compiling tests/mnist_accel.c for AXI SoC..."
	riscv64-unknown-elf-gcc -march=rv32im -mabi=ilp32 -O2 -ffreestanding -nostdlib -nostartfiles \
	    -T riscv_axi.ld -o mnist_accel.elf $(ASM) tests/mnist_accel.c

mnist_accel.hex: mnist_accel.elf hex_convert.py
	riscv64-unknown-elf-objcopy -O verilog mnist_accel.elf /tmp/mnist_temp.hex
	python3 hex_convert.py < /tmp/mnist_temp.hex > mnist_accel.hex
	rm -f /tmp/mnist_temp.hex
	@echo "Generated mnist_accel.hex ($$(wc -l < mnist_accel.hex) words)"

mac-soc-v: mnist_accel.hex
	rm -rf obj_dir_macsoc; mkdir -p obj_dir_macsoc
	verilator --cc $(VERILATOR_FLAGS) -O2 --top-module riscv_axi_system \
	    -Mdir obj_dir_macsoc --exe ../sim_mac_soc.cpp -CFLAGS "-I.. -O2" $(VERILATOR_RTLS)
	$(MAKE) -C obj_dir_macsoc -f Vriscv_axi_system.mk
	obj_dir_macsoc/Vriscv_axi_system

mnist-weights:
	python3 tools/train_mnist_int8.py

# ── Clean ─────────────────────────────────────────────────────────────────────
clean:
	rm -f program.hex program.elf uart_program.hex uart_program.elf \
	      interrupt_test.elf mnist_accel.elf mnist_accel.hex \
	      riscv_sim riscv_axi_tb riscv_axi_tb_3x3 riscv_uart_tb \
	      *.vcd /tmp/temp.hex /tmp/uart_temp.hex /tmp/mnist_temp.hex
	rm -rf obj_dir_axi obj_dir_uart obj_dir_jtag obj_dir_dbg obj_dir_mac obj_dir_macsoc
