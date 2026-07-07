#!/usr/bin/env bash
# test_openocd_flow.sh — automated end-to-end test of the OpenOCD/GDB
# toolchain: real JTAG load + reset-halt + resume against the Verilator
# simulation, with no $readmemh/backdoor memory loading anywhere in the
# path (see instruction_mem.v and sim_openocd_bridge.cpp's headers).
#
# Pipeline:
#   1. Build uart_program.elf and the sim_openocd_bridge Verilator binary.
#   2. Launch the simulation in the background (remote_bitbang on :9824).
#   3. Launch OpenOCD in the background (openocd.cfg: attaches, runs
#      `reset halt`, starts the gdbserver on :3333).
#   4. Run gdb-multiarch in batch mode (load_elf.gdb): load uart_program.elf
#      over JTAG/SBA, resume.
#   5. Check the simulation's captured UART output for "Hello AXI SoC!".
#   6. Clean up both background processes regardless of outcome.
set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

LOGDIR="$(mktemp -d /tmp/riscv_openocd_test.XXXXXX)"
SIM_LOG="$LOGDIR/sim.log"
OPENOCD_LOG="$LOGDIR/openocd.log"
GDB_LOG="$LOGDIR/gdb.log"

SIM_PID=""
OPENOCD_PID=""

cleanup() {
    [ -n "$OPENOCD_PID" ] && kill "$OPENOCD_PID" >/dev/null 2>&1
    [ -n "$SIM_PID" ]     && kill "$SIM_PID" >/dev/null 2>&1
    wait 2>/dev/null
}
trap cleanup EXIT

echo "==> Logs: $LOGDIR"

echo "==> [1/5] Building uart_program.elf + sim_openocd_bridge ..."
if ! make obj_dir_dbg/Vriscv_axi_system > "$LOGDIR/build.log" 2>&1; then
    echo "FAIL: build failed — see $LOGDIR/build.log"
    tail -40 "$LOGDIR/build.log"
    exit 1
fi

echo "==> [2/5] Launching Verilator simulation (remote_bitbang :9824) ..."
obj_dir_dbg/Vriscv_axi_system > "$SIM_LOG" 2>&1 &
SIM_PID=$!
sleep 1
if ! kill -0 "$SIM_PID" 2>/dev/null; then
    echo "FAIL: simulation exited immediately — see $SIM_LOG"
    cat "$SIM_LOG"
    exit 1
fi

echo "==> [3/5] Launching OpenOCD (openocd.cfg) ..."
openocd -f openocd.cfg > "$OPENOCD_LOG" 2>&1 &
OPENOCD_PID=$!

# Wait for OpenOCD's gdbserver to come up (poll its log) rather than a
# fixed sleep — `init` + `reset halt` in openocd.cfg run during this window.
GDBSERVER_UP=0
for i in $(seq 1 30); do
    if grep -q "Listening on port 3333 for gdb connections" "$OPENOCD_LOG" 2>/dev/null; then
        GDBSERVER_UP=1
        break
    fi
    if ! kill -0 "$OPENOCD_PID" 2>/dev/null; then
        echo "FAIL: OpenOCD exited early — see $OPENOCD_LOG"
        cat "$OPENOCD_LOG"
        exit 1
    fi
    sleep 0.5
done
if [ "$GDBSERVER_UP" -ne 1 ]; then
    echo "FAIL: OpenOCD's gdbserver never came up — see $OPENOCD_LOG"
    cat "$OPENOCD_LOG"
    exit 1
fi

echo "==> [4/5] Running gdb-multiarch (load_elf.gdb) ..."
timeout 15 gdb-multiarch -batch -x load_elf.gdb > "$GDB_LOG" 2>&1
GDB_EXIT=$?
# 124 = killed by `timeout`, expected here: `continue` blocks forever since
# UART.C spins in an infinite loop after printing (see load_elf.gdb).
if [ "$GDB_EXIT" -ne 0 ] && [ "$GDB_EXIT" -ne 124 ]; then
    echo "WARNING: gdb-multiarch exited with code $GDB_EXIT — see $GDB_LOG"
fi

echo "==> Letting the program run a bit longer to finish transmitting ..."
sleep 3

echo "==> [5/5] Checking simulation output for \"Hello AXI SoC!\" ..."
RECEIVED="$(grep "UART TX byte\[" "$SIM_LOG" | sed -n "s/.*'\(.\)'.*/\1/p" | tr -d '\n')"
EXPECTED="Hello AXI SoC!."   # trailing '.' is how the harness prints the non-printable '\n' byte

echo "    received: $RECEIVED"
echo "    expected: $EXPECTED"

if [ "$RECEIVED" = "$EXPECTED" ]; then
    echo ""
    echo "PASS: real JTAG load + reset-halt + resume produced \"Hello AXI SoC!\" over UART."
    exit 0
else
    echo ""
    echo "FAIL: UART output did not match. Logs kept in $LOGDIR:"
    echo "  sim:     $SIM_LOG"
    echo "  openocd: $OPENOCD_LOG"
    echo "  gdb:     $GDB_LOG"
    exit 1
fi
