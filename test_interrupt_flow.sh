#!/usr/bin/env bash
# test_interrupt_flow.sh — automated end-to-end test of the PLIC->core
# interrupt-vectoring path (architecture doc Sec 6.7), over real JTAG/
# OpenOCD/GDB. Structurally identical to test_openocd_flow.sh (see that
# file for the full step-by-step rationale) with two differences: it
# loads interrupt_test.elf instead of uart_program.elf (via
# load_interrupt.gdb), and it checks for the extra trailing '!' that only
# appears if the core genuinely took the vectored jump to 0x40 and the
# ISR's claim genuinely cleared the interrupt (see tests/interrupt_test.S's
# header for why a hung PC-at-0x40 or a missing '!' each point at a
# specific, different failure).
#
# sim_openocd_bridge.cpp / obj_dir_dbg/Vriscv_axi_system are reused as-is
# from the OpenOCD/GDB toolchain work -- the simulator binary never
# embeds or depends on which ELF is loaded over JTAG, only load_interrupt.
# gdb's `file`/`load` commands determine that.
set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

LOGDIR="$(mktemp -d /tmp/riscv_interrupt_test.XXXXXX)"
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

echo "==> [1/5] Building interrupt_test.elf + sim_openocd_bridge ..."
if ! make interrupt_test.elf > "$LOGDIR/build.log" 2>&1; then
    echo "FAIL: interrupt_test.elf build failed — see $LOGDIR/build.log"
    tail -40 "$LOGDIR/build.log"
    exit 1
fi
if ! make obj_dir_dbg/Vriscv_axi_system >> "$LOGDIR/build.log" 2>&1; then
    echo "FAIL: simulator build failed — see $LOGDIR/build.log"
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

echo "==> [4/5] Running gdb-multiarch (load_interrupt.gdb) ..."
timeout 15 gdb-multiarch -batch -x load_interrupt.gdb > "$GDB_LOG" 2>&1
GDB_EXIT=$?
# 124 = killed by `timeout`, expected here: `continue` blocks forever since
# both main_done and isr_done spin in infinite loops (see load_interrupt.gdb).
if [ "$GDB_EXIT" -ne 0 ] && [ "$GDB_EXIT" -ne 124 ]; then
    echo "WARNING: gdb-multiarch exited with code $GDB_EXIT — see $GDB_LOG"
fi

echo "==> Letting the program run a bit longer to finish transmitting ..."
sleep 3

echo "==> [5/5] Checking simulation output for \"Hello Rajendra Sir!\" + interrupt proof ..."
RECEIVED="$(grep "UART TX byte\[" "$SIM_LOG" | sed -n "s/.*'\(.\)'.*/\1/p" | tr -d '\n')"
# trailing '.' is how the harness prints the non-printable '\n' byte; the
# final '!' only appears if the ISR at 0x40 actually ran (see
# tests/interrupt_test.S's header for what a broken wiring would look
# like instead: either no trailing '!' at all, or the sim hanging with
# the core's pc stuck at 0x40 forever).
EXPECTED="Hello Rajendra Sir!.!"

echo "    received: $RECEIVED"
echo "    expected: $EXPECTED"

if [ "$RECEIVED" = "$EXPECTED" ]; then
    echo ""
    echo "PASS: PLIC->core interrupt vectoring verified over real JTAG -- ISR at 0x40 ran and printed '!'."
    exit 0
else
    echo ""
    echo "FAIL: UART output did not match. Logs kept in $LOGDIR:"
    echo "  sim:     $SIM_LOG"
    echo "  openocd: $OPENOCD_LOG"
    echo "  gdb:     $GDB_LOG"
    exit 1
fi
