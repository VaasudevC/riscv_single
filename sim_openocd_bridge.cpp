// sim_openocd_bridge — remote_bitbang TCP bridge between OpenOCD and the
// full two-tier riscv_axi_system Verilator model.
//
// Unlike sim_jtag_dtm.cpp (a fixed, deterministic bit-banged proof sequence
// against a fake AXI slave) or sim_axi_regress.cpp/sim_uart_regress.cpp
// (bus regressions that backdoor-load memory directly), this harness never
// pokes memory and never drives JTAG itself — the only way a program gets
// into IMEM/DMEM here is via a real, live OpenOCD session: JTAG -> DTM ->
// SBA -> AXI4-Lite, exactly as it would on real hardware. See openocd.cfg
// for the target-side configuration this talks to.
//
// Protocol (OpenOCD's `remote_bitbang` interface driver — one ASCII byte
// per operation, no framing):
//   '0'-'7'   set {tck,tms,tdi} = bits 2,1,0 of (char - '0'); no reply
//   'R'       sample td_o; reply with one byte '0' or '1'
//   'r'/'s'/'t'/'u'  set {trst,srst} = {0,0}/{0,1}/{1,0}/{1,1}; no reply
//   'Q'       quit
//
// srst is intentionally NOT wired to riscv_axi_system's `reset`/`dm_reset`
// — see the boot-sequencing comment in main() for why those are driven
// autonomously by this harness instead, independent of whatever OpenOCD
// does with srst.
#include "Vriscv_axi_system.h"
#include "Vriscv_axi_system__Syms.h"
#include "verilated.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <chrono>
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <unistd.h>

static Vriscv_axi_system* top;
static int rx_count = 0;

static void tick() {
    top->clk = 0; top->eval();
    top->clk = 1; top->eval();

    // Checked after every single tick (not once per batch): s_axis_tvalid/
    // tready is a one-cycle pulse per byte (mirrors sim_uart_regress.cpp's
    // capture strategy) — polling only once per multi-tick batch would
    // silently drop bytes whose pulse came and went earlier in the batch.
    auto& syms = *top->__VlSymsp;
    if (syms.TOP__riscv_axi_system__uart0.s_axis_tvalid &&
        syms.TOP__riscv_axi_system__uart0.s_axis_tready) {
        uint8_t b = syms.TOP__riscv_axi_system__uart0.s_axis_tdata;
        printf("UART TX byte[%d] = 0x%02x '%c'\n", rx_count, b,
               (b >= 0x20 && b <= 0x7e) ? (char)b : '.');
        fflush(stdout);
        rx_count++;
    }
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    top = new Vriscv_axi_system;

    int port = 9824;
    if (argc > 1) port = atoi(argv[1]);

    int listen_fd = socket(AF_INET, SOCK_STREAM, 0);
    int opt = 1;
    setsockopt(listen_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    sockaddr_in addr{};
    addr.sin_family      = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;
    addr.sin_port        = htons(port);
    if (bind(listen_fd, (sockaddr*)&addr, sizeof(addr)) < 0) {
        perror("bind"); return 1;
    }
    listen(listen_fd, 1);
    printf("sim_openocd_bridge: listening on localhost:%d for OpenOCD remote_bitbang...\n", port);
    fflush(stdout);

    int fd = accept(listen_fd, nullptr, nullptr);
    if (fd < 0) { perror("accept"); return 1; }
    int one = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    printf("sim_openocd_bridge: OpenOCD connected.\n");
    fflush(stdout);

    // ---- Normal boot: both resets pulsed briefly, then released, same as
    // every other harness in this repo. There is no special "hold reset
    // until halt is requested" dance here: dm_reset and reset can both be
    // released early because OpenOCD's own `reset halt` command (see
    // openocd.cfg) drives the real dmcontrol.ndmreset + haltreq sequence
    // over JTAG once it's ready, which is what actually guarantees the
    // core halts at its reset vector (PC=0x0, == _start in riscv_axi.ld) —
    // regardless of whatever the core did in the meantime on uninitialized
    // IMEM before OpenOCD attached. See jtag_dtm.v/riscv_axi_system.v's
    // ndmreset wiring and the architecture doc for the full reasoning.
    top->reset    = 1;
    top->dm_reset = 1;
    top->uart_rxd = 1;
    top->tck_i    = 0;
    top->tms_i    = 1;
    top->trst_ni  = 0;
    top->td_i     = 0;
    top->clk      = 0;
    top->eval();
    for (int i = 0; i < 8; i++) tick();
    top->reset    = 0;
    top->dm_reset = 0;
    printf("sim_openocd_bridge: reset released, SoC booting.\n");
    fflush(stdout);

    // UART bytes are captured/printed inside tick() as they arrive, so the
    // driving bash script can grep this process's stdout for the expected
    // string.
    const auto t_start = std::chrono::steady_clock::now();
    // UART.C runs at the real prescale (868, i.e. genuine 115200 baud at
    // 100MHz — nothing backdoors this to a faster prescale in this flow,
    // unlike sim_uart_regress.cpp), so transmitting all 15 bytes takes
    // ~8680 cycles/byte * 15 ~= 130,000 cycles after resume. Generous cap.
    const int  kMaxSeconds = 180;
    long long  total_ticks = 0;
    auto       t_last_progress = t_start;

    char rxbuf[256];
    for (;;) {
        // Non-blocking poll: never block waiting for a JTAG byte that may
        // never come (e.g. once the target has been resumed and OpenOCD
        // has gone quiet) — the sim must keep running in that case, not
        // stall waiting on the socket.
        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(fd, &rfds);
        timeval tv{0, 0};
        int nready = select(fd + 1, &rfds, nullptr, nullptr, &tv);

        if (nready > 0) {
            ssize_t n = read(fd, rxbuf, sizeof(rxbuf));
            if (n <= 0) {
                printf("sim_openocd_bridge: OpenOCD disconnected.\n");
                break;
            }
            for (ssize_t i = 0; i < n; i++) {
                char c = rxbuf[i];
                if (c >= '0' && c <= '7') {
                    int v = c - '0';
                    top->tck_i = (v >> 2) & 1;
                    top->tms_i = (v >> 1) & 1;
                    top->td_i  = v & 1;
                    top->eval();
                    // Generous system-clock headroom around every JTAG
                    // edge: dmi_jtag.sv's own request FSM and the 4-phase
                    // CDC handshake are clocked on tck_i and clk
                    // independently and need real edges on both domains to
                    // make progress (same reasoning as sim_jtag_dtm.cpp's
                    // tck_pulse(), discovered debugging that harness, which
                    // needed ~160 sys-clock edges of idle padding after a
                    // DMI transaction's shift completed). OpenOCD doesn't
                    // insert that idle padding itself, so it has to come
                    // from here instead.
                    for (int k = 0; k < 20; k++) tick();
                } else if (c == 'R') {
                    char reply = top->td_o ? '1' : '0';
                    ssize_t written = write(fd, &reply, 1);
                    (void)written;
                }
                // Per OpenOCD's remote_bitbang.txt: r=Reset(trst=0,srst=0),
                // s=Reset(trst=0,srst=1), t=Reset(trst=1,srst=0),
                // u=Reset(trst=1,srst=1) — trst_ni is simply ~trst; srst is
                // intentionally ignored (see file header).
                else if (c == 'r') { top->trst_ni = 1; top->eval(); }
                  else if (c == 's') { top->trst_ni = 1; top->eval(); }
                  else if (c == 't') { top->trst_ni = 0; top->eval(); }
                  else if (c == 'u') { top->trst_ni = 0; top->eval(); }
                  else if (c == 'Q') {
                    printf("sim_openocd_bridge: quit requested.\n");
                    goto done;
                }
            }
        }

        // Keep the system clock running every iteration regardless of
        // JTAG traffic, so a resumed program actually executes in between
        // (or in the absence of) JTAG bytes. Batch size matters: at real
        // UART prescale (868), transmitting the whole string takes ~130K
        // cycles post-resume, and select()'s per-call overhead otherwise
        // dominates if the batch is too small.
        for (int k = 0; k < 2000; k++) tick();
        total_ticks += 2000;

        {
            auto& syms = *top->__VlSymsp;
            auto now = std::chrono::steady_clock::now();
            if (std::chrono::duration_cast<std::chrono::seconds>(now - t_last_progress).count() >= 5) {
                t_last_progress = now;
                printf("sim_openocd_bridge: progress -- %lld ticks, pc=0x%08x, halt_req=%d, core_halted=%d, plic_irq=%d\n",
                       total_ticks,
                       syms.TOP__riscv_axi_system__cpu.if_addr,
                       syms.TOP__riscv_axi_system.halt_req,
                       syms.TOP__riscv_axi_system.core_halted,
                       syms.TOP__riscv_axi_system.plic_irq);
                fflush(stdout);
            }
        }

        auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(
            std::chrono::steady_clock::now() - t_start).count();
        if (elapsed > kMaxSeconds) {
            printf("sim_openocd_bridge: TIMEOUT after %ds — giving up.\n", kMaxSeconds);
            break;
        }
    }
done:
    top->final();
    close(fd);
    close(listen_fd);
    delete top;
    return 0;
}
