// sim_mac_accel.cpp — constrained-random, self-checking Verilator harness
// for mac_accel.v standalone (no CPU, no crossbar: the harness IS the AXI
// master).  This is the executable half of the Phase-4 verification
// environment; tb_mac_accel.sv is the same plan written in SystemVerilog
// (class-based stimulus + covergroups) for a commercial simulator, which
// Verilator 4.038 cannot run.
//
// What it does, per test:
//   * AXI4-Lite BFM with randomised AW/W ordering (AW first / W first /
//     same cycle), randomised address-phase wait states and randomised
//     BREADY/RREADY backpressure — every transaction, not just some.
//   * Shadow memories + the bit-accurate reference model (mac_ref.h).
//   * Scoreboard: (1) every result write the DUT emits is caught on the
//     cycle it happens via the public res_we/res_idx/res_data strobes and
//     compared — index, value AND cycle number — with the model's trace;
//     (2) BUSY_CYC must equal the model's busy_cycles() exactly; (3) result
//     and activation SRAMs are read back over AXI and compared byte for
//     byte; (4) OVF / CMD_DROPPED / FIFO_* status bits are predicted.
//   * Functional coverage counters (AXI handshake states, accumulator
//     bounds/overflow, FIFO full/empty edges, K/N/flag bins), printed as a
//     table at the end.  Mirrors the covergroups in tb_mac_accel.sv.
//
// Build/run: make mac-test-v [SEED=n] [ITERS=n]
#include "Vmac_accel.h"
#include "Vmac_accel__Syms.h"
#include "verilated.h"
#include "mac_ref.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <random>
#include <string>
#include <vector>

using namespace macref;

static int g_fail = 0;
#define CHECK(cond, ...) do { if (!(cond)) { g_fail++; printf("FAIL @cy %llu: ", (unsigned long long)bfm.cyc); printf(__VA_ARGS__); printf("\n"); } } while (0)

// ── functional coverage ──────────────────────────────────────────────────
struct Coverage {
    std::map<std::string, uint64_t> bins;
    void hit(const std::string& b) { bins[b]++; }
    void report() const {
        printf("\n=== FUNCTIONAL COVERAGE ===\n");
        for (auto& kv : bins) printf("  %-40s %llu\n", kv.first.c_str(), (unsigned long long)kv.second);
    }
};

// ── AXI4-Lite bus-functional model with random timing ────────────────────
struct Bfm {
    Vmac_accel* top;
    uint64_t    cyc = 0;
    std::mt19937 rng;
    Coverage    cov;

    // cycle-level monitor state
    struct ResEvt { uint64_t cyc; uint32_t idx; int32_t val; };
    std::vector<ResEvt> res_events;
    uint64_t  last_load_cyc = 0;      // cycle at which state most recently became LOAD
    uint32_t  prev_state = 0;
    uint32_t  prev_fifo = 0;

    Bfm(Vmac_accel* t, uint32_t seed) : top(t), rng(seed) {}
    // Verilator 4.038: the top module's public internals live on the symbol
    // table's TOP__<module> object, not on the Vmac_accel class itself.
    Vmac_accel_mac_accel& syms() { return top->__VlSymsp->TOP__mac_accel; }
    uint32_t rnd(uint32_t lo, uint32_t hi) { return std::uniform_int_distribution<uint32_t>(lo, hi)(rng); }
    bool chance(int pct) { return rnd(0, 99) < (uint32_t)pct; }

    void sample_monitor() {
        uint32_t st = syms().state;
        if (st == 1 && prev_state != 1) last_load_cyc = cyc;
        prev_state = st;
        if (syms().res_we)
            res_events.push_back({cyc, (uint32_t)syms().res_idx, (int32_t)syms().res_data});
        uint32_t fc = syms().cq_cnt;
        cov.hit("fifo.count=" + std::to_string(fc));
        if (fc == CMD_DEPTH && prev_fifo != CMD_DEPTH) cov.hit("fifo.became_full");
        if (fc == 0 && prev_fifo != 0)                 cov.hit("fifo.became_empty");
        prev_fifo = fc;
    }

    void tick() {
        top->clk = 0; top->eval();
        top->clk = 1; top->eval();
        cyc++;
        sample_monitor();
    }

    void idle(int n) { for (int i = 0; i < n; i++) tick(); }

    // One write transaction; returns BRESP.
    uint32_t write(uint32_t addr, uint32_t data, uint32_t strb = 0xF) {
        int aw_d = rnd(0, 3), w_d = rnd(0, 3);
        bool aw_done = false, w_done = false, aw_fired_first = false, w_fired_first = false;
        uint32_t resp = 0;
        for (int guard = 0; guard < 200; guard++) {
            top->s_axil_awaddr  = addr;
            top->s_axil_awprot  = 0;
            top->s_axil_awvalid = (!aw_done && aw_d == 0);
            top->s_axil_wdata   = data;
            top->s_axil_wstrb   = strb;
            top->s_axil_wvalid  = (!w_done && w_d == 0);
            top->s_axil_bready  = chance(70);
            top->eval();
            bool aw_fire = top->s_axil_awvalid && top->s_axil_awready;
            bool w_fire  = top->s_axil_wvalid  && top->s_axil_wready;
            bool b_fire  = top->s_axil_bvalid  && top->s_axil_bready;
            if (top->s_axil_awvalid && !top->s_axil_awready) cov.hit("axi.aw.wait_state");
            if (top->s_axil_wvalid  && !top->s_axil_wready)  cov.hit("axi.w.wait_state");
            if (top->s_axil_bvalid  && !top->s_axil_bready)  cov.hit("axi.b.backpressure");
            if (aw_fire && w_fire) cov.hit("axi.aw_w.same_cycle");
            else if (aw_fire && !w_done) aw_fired_first = true;
            else if (w_fire && !aw_done) w_fired_first = true;
            if (b_fire) resp = top->s_axil_bresp;
            tick();
            if (aw_fire) aw_done = true; else if (aw_d > 0) aw_d--;
            if (w_fire)  w_done  = true; else if (w_d  > 0) w_d--;
            if (b_fire) {
                if (aw_fired_first) cov.hit("axi.aw_before_w");
                if (w_fired_first)  cov.hit("axi.w_before_aw");
                cov.hit(resp == 0 ? "axi.bresp.OKAY" : "axi.bresp.SLVERR");
                top->s_axil_awvalid = 0; top->s_axil_wvalid = 0; top->s_axil_bready = 0;
                return resp;
            }
        }
        printf("FAIL: write to 0x%04x timed out\n", addr); g_fail++;
        return 3;
    }

    uint32_t read(uint32_t addr) {
        int ar_d = rnd(0, 3);
        bool ar_done = false;
        for (int guard = 0; guard < 200; guard++) {
            top->s_axil_araddr  = addr;
            top->s_axil_arprot  = 0;
            top->s_axil_arvalid = (!ar_done && ar_d == 0);
            top->s_axil_rready  = chance(70);
            top->eval();
            bool ar_fire = top->s_axil_arvalid && top->s_axil_arready;
            bool r_fire  = top->s_axil_rvalid  && top->s_axil_rready;
            if (top->s_axil_arvalid && !top->s_axil_arready) cov.hit("axi.ar.wait_state");
            if (top->s_axil_rvalid  && !top->s_axil_rready)  cov.hit("axi.r.backpressure");
            uint32_t data = top->s_axil_rdata;
            tick();
            if (ar_fire) ar_done = true; else if (ar_d > 0) ar_d--;
            if (r_fire) {
                top->s_axil_arvalid = 0; top->s_axil_rready = 0;
                return data;
            }
        }
        printf("FAIL: read from 0x%04x timed out\n", addr); g_fail++;
        return 0xDEADBEEF;
    }

    uint32_t status() { return read(REG_STATUS); }
    void wait_done(int max_cycles = 200000) {
        for (int i = 0; i < max_cycles; i += 8) {
            uint32_t s = status();
            if ((s & ST_DONE) && !(s & ST_BUSY)) return;
        }
        printf("FAIL: DONE never seen\n"); g_fail++;
    }
};

// ── shadow-memory helpers (also keep the ref Mem in sync) ────────────────
static void w_bytes(Bfm& bfm, Mem& m, uint32_t region_off, uint8_t* shadow, uint32_t nbytes, bool random_strobes) {
    for (uint32_t off = 0; off < nbytes; off += 4) {
        uint32_t strb = random_strobes ? bfm.rnd(1, 15) : 0xF;
        uint32_t word = bfm.rnd(0, 0xFFFFFFFF);
        for (int b = 0; b < 4; b++)
            if (strb & (1u << b)) shadow[off + b] = (word >> (8 * b)) & 0xFF;
        uint32_t r = bfm.write(region_off + off, word, strb);
        CHECK(r == 0, "OKAY expected on write to 0x%04x", region_off + off);
        (void)m;
    }
}

static void verify_bytes(Bfm& bfm, uint32_t region_off, const uint8_t* shadow, uint32_t nbytes, const char* what) {
    for (uint32_t off = 0; off < nbytes; off += 4) {
        uint32_t got = bfm.read(region_off + off);
        uint32_t exp = shadow[off] | (shadow[off+1] << 8) | (shadow[off+2] << 16) | ((uint32_t)shadow[off+3] << 24);
        CHECK(got == exp, "%s[0x%04x] = 0x%08x, expected 0x%08x", what, off, got, exp);
        if (got != exp) return;   // don't spam
    }
}

static void push_cmd(Bfm& bfm, const Cmd& c) {
    bfm.write(REG_K, c.k);
    bfm.write(REG_N, c.n);
    bfm.write(REG_WBASE, c.wbase);
    bfm.write(REG_FLAGS, c.flags);
    bfm.write(REG_CTRL, 1);
}

static void cover_cmd(Coverage& cov, const Cmd& c) {
    cov.hit(c.k == 0 ? "k.zero" : c.k < COLS ? "k.partial_single_chunk" : c.k % COLS == 0 ? "k.multiple_of_cols" : "k.non_multiple");
    if (c.k == A_BYTES) cov.hit("k.max");
    cov.hit(c.n == 0 ? "n.zero" : c.n < ROWS ? "n.partial_single_tile" : c.n % ROWS == 0 ? "n.multiple_of_rows" : "n.non_multiple");
    if (c.n == N_MAX) cov.hit("n.max");
    cov.hit(c.bias_en() ? "flag.bias_en" : "flag.bias_off");
    cov.hit(c.relu() ? "flag.relu" : "flag.no_relu");
    cov.hit(c.act_wb() ? "flag.act_wb" : "flag.no_act_wb");
    if (c.act_wb()) cov.hit(c.src() == c.dst() ? "flag.act_wb.in_place" : "flag.act_wb.ping_pong");
    cov.hit(c.shift() == 0 ? "shift.0" : c.shift() < 16 ? "shift.1_15" : "shift.16_31");
    if (c.wbase + c.tiles() * c.chunks() > W_ROWS) cov.hit("wbase.wraps");
}

static void cover_results(Coverage& cov, const Trace& t) {
    for (auto& w : t.writes) {
        int32_t v = w.val;
        cov.hit(v == INT32_MIN ? "acc.INT32_MIN" : v < -(1 << 30) ? "acc.[-2^31,-2^30)" : v < 0 ? "acc.[-2^30,0)" :
                v == 0 ? "acc.zero" : v <= (1 << 30) ? "acc.(0,2^30]" : v == INT32_MAX ? "acc.INT32_MAX" : "acc.(2^30,2^31)");
    }
    cov.hit(t.ovf ? "acc.overflow" : "acc.no_overflow");
}

// Run one command end to end and check everything.
static void run_and_check(Bfm& bfm, Mem& m, const Cmd& c, const char* tag) {
    Trace t;
    Mem before = m;                       // ref mutates m (results + act writeback)
    run(m, c, t);
    cover_cmd(bfm.cov, c);
    cover_results(bfm.cov, t);

    bfm.write(REG_STATUS, ST_DONE | ST_OVF);   // W1C stale bits
    uint32_t busy0 = bfm.read(REG_BUSYCYC);
    bfm.res_events.clear();
    push_cmd(bfm, c);
    bfm.wait_done();
    uint32_t busy1 = bfm.read(REG_BUSYCYC);
    uint32_t st    = bfm.status();

    // (1) cycle-by-cycle result writes
    CHECK(bfm.res_events.size() == t.writes.size(), "%s: DUT emitted %zu result writes, model %zu",
          tag, bfm.res_events.size(), t.writes.size());
    size_t n = std::min(bfm.res_events.size(), t.writes.size());
    for (size_t i = 0; i < n; i++) {
        auto& e = bfm.res_events[i]; auto& w = t.writes[i];
        // STORE row r of tile t is visible on res_we at
        //   load_cycle + 1(LOAD) + t*(chunks+ROWS+7) + 2(TILE_INIT*) + chunks + 4(DRAIN) + r + 1(reg)
        uint64_t exp_cyc = bfm.last_load_cyc + 1 + (uint64_t)w.tile * (c.chunks() + ROWS + 7) + 2 + c.chunks() + 4 + w.row + 1;
        CHECK(e.idx == w.idx && e.val == w.val, "%s: write #%zu = result[%u]=%d, model result[%u]=%d",
              tag, i, e.idx, e.val, w.idx, w.val);
        CHECK(e.cyc == exp_cyc, "%s: write #%zu (result[%u]) at cycle %llu, model predicts %llu",
              tag, i, w.idx, (unsigned long long)e.cyc, (unsigned long long)exp_cyc);
        if (e.idx != w.idx || e.val != w.val || e.cyc != exp_cyc) break;
    }
    // (2) FSM occupancy
    CHECK(busy1 - busy0 == t.busy_cycles, "%s: BUSY_CYC delta %u, model %u (k=%u n=%u chunks=%u tiles=%u)",
          tag, busy1 - busy0, t.busy_cycles, c.k, c.n, c.chunks(), c.tiles());
    // (3) memories
    verify_bytes(bfm, OFF_RESULT, (const uint8_t*)m.r, sizeof(m.r), "RESULT");
    verify_bytes(bfm, OFF_ACT0, m.a, 2 * A_BYTES, "ACT");
    // (4) status
    CHECK(((st & ST_OVF) != 0) == t.ovf, "%s: STATUS.OVF=%d, model %d", tag, (st & ST_OVF) != 0, t.ovf);
    CHECK((st & (ST_BUSY)) == 0 && (st & ST_DONE) && (st & ST_FIFO_EMPTY), "%s: bad final STATUS 0x%08x", tag, st);
    (void)before;
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    uint32_t seed = 1, iters = 60;
    for (int i = 1; i < argc; i++) {
        if (!strncmp(argv[i], "+seed=", 6))  seed  = atoi(argv[i] + 6);
        if (!strncmp(argv[i], "+iters=", 7)) iters = atoi(argv[i] + 7);
    }
    printf("sim_mac_accel: seed=%u iters=%u\n", seed, iters);

    Vmac_accel* top = new Vmac_accel;
    Bfm bfm(top, seed);
    Mem m;

    top->clk = 0; top->rst = 1;
    top->s_axil_awvalid = 0; top->s_axil_wvalid = 0; top->s_axil_bready = 0;
    top->s_axil_arvalid = 0; top->s_axil_rready = 0;
    top->eval();
    bfm.idle(3);
    top->rst = 0;
    bfm.idle(2);

    // ── T1: reset values, ID, register RW ────────────────────────────────
    printf("T1: registers\n");
    CHECK(bfm.read(REG_ID) == ID_VALUE, "ID = 0x%08x, expected 0x%08x", bfm.read(REG_ID), ID_VALUE);
    CHECK(bfm.status() == (ST_DONE * 0 | ST_FIFO_EMPTY), "reset STATUS = 0x%08x", bfm.status());
    bfm.write(REG_K, 0x7FF); CHECK(bfm.read(REG_K) == 0x7FF, "CFG_K rw");
    bfm.write(REG_N, 0x7F);  CHECK(bfm.read(REG_N) == 0x7F,  "CFG_N rw");
    bfm.write(REG_WBASE, 0x1FF); CHECK(bfm.read(REG_WBASE) == 0x1FF, "CFG_WBASE rw");
    bfm.write(REG_FLAGS, 0x1F1F); CHECK(bfm.read(REG_FLAGS) == 0x1F1F, "CFG_FLAGS rw");
    bfm.write(REG_CTRL, 0x10);  CHECK(bfm.read(REG_CTRL) == 0x10, "IRQ_EN rw");
    bfm.write(REG_CTRL, 0x00);
    uint32_t c0 = bfm.read(REG_CYC_LO), c1 = bfm.read(REG_CYC_LO);
    CHECK(c1 > c0, "cycle counter not advancing (%u -> %u)", c0, c1);

    // ── T2: SLVERR on read-only / undefined targets ───────────────────────
    printf("T2: SLVERR\n");
    CHECK(bfm.write(OFF_RESULT + 4, 0x12345678) == 2, "write to RESULT must SLVERR");
    CHECK(bfm.write(0x0040, 0x1) == 2, "write to undefined reg must SLVERR");
    CHECK(bfm.write(0x4000, 0x1) == 2, "write to hole 0x4000 must SLVERR");
    CHECK(bfm.write(REG_CYC_LO, 0x1) == 2, "write to CYCLE_LO must SLVERR");
    CHECK(bfm.write(OFF_ACT0 + 0x800, 0x1) == 2, "write above ACT1 must SLVERR");

    // ── T3: memory byte-strobe paths vs shadow ────────────────────────────
    printf("T3: memories with random byte strobes\n");
    w_bytes(bfm, m, OFF_WEIGHT, m.w, 4096, true);          // first 64 rows fully random strobes
    w_bytes(bfm, m, OFF_ACT0, m.a, 2 * A_BYTES, true);
    w_bytes(bfm, m, OFF_BIAS, (uint8_t*)m.b, sizeof(m.b), true);
    verify_bytes(bfm, OFF_WEIGHT, m.w, 4096, "WEIGHT");
    verify_bytes(bfm, OFF_ACT0, m.a, 2 * A_BYTES, "ACT");
    verify_bytes(bfm, OFF_BIAS, (const uint8_t*)m.b, sizeof(m.b), "BIAS");

    // ── T4: directed sanity command (K=8, N=1, known numbers) ─────────────
    printf("T4: directed dot product\n");
    {
        for (int i = 0; i < 8; i++) { m.w[i] = (uint8_t)(int8_t)(i - 3); bfm.write(OFF_WEIGHT + (i & ~3), 0, 0); }
        for (int i = 0; i < 8; i += 4) bfm.write(OFF_WEIGHT + i, m.w[i] | (m.w[i+1] << 8) | (m.w[i+2] << 16) | ((uint32_t)m.w[i+3] << 24));
        for (int i = 0; i < 8; i++) m.a[i] = (uint8_t)(int8_t)(2 * i - 5);
        for (int i = 0; i < 8; i += 4) bfm.write(OFF_ACT0 + i, m.a[i] | (m.a[i+1] << 8) | (m.a[i+2] << 16) | ((uint32_t)m.a[i+3] << 24));
        m.b[0] = 1000; bfm.write(OFF_BIAS, 1000);
        Cmd c; c.k = 8; c.n = 1; c.wbase = 0; c.flags = F_BIAS_EN;
        run_and_check(bfm, m, c, "T4");
        int32_t expect = 1000; for (int i = 0; i < 8; i++) expect += (i - 3) * (2 * i - 5);
        CHECK(m.r[0] == expect, "T4: model result %d vs hand %d", m.r[0], expect);
    }

    // ── T5: constrained-random commands ──────────────────────────────────
    printf("T5: %u constrained-random commands\n", iters);
    w_bytes(bfm, m, OFF_WEIGHT, m.w, W_ROWS * W_ROW_BYTES, false);   // whole weight SRAM
    for (uint32_t it = 0; it < iters; it++) {
        // Re-randomise a slice of each memory every iteration so the data
        // isn't stale, occasionally with extreme values to stress the tree.
        int mode = bfm.rnd(0, 3);
        uint32_t wrow0 = bfm.rnd(0, W_ROWS - 1), nrows = bfm.rnd(1, 16);
        for (uint32_t r = wrow0; r < wrow0 + nrows && r < W_ROWS; r++)
            for (int b = 0; b < W_ROW_BYTES; b++)
                m.w[r * W_ROW_BYTES + b] = mode == 0 ? 0x80 : mode == 1 ? 0x7F : bfm.rnd(0, 255);
        for (uint32_t r = wrow0; r < wrow0 + nrows && r < W_ROWS; r++)
            for (int b = 0; b < W_ROW_BYTES; b += 4) {
                const uint8_t* p = &m.w[r * W_ROW_BYTES + b];
                bfm.write(OFF_WEIGHT + r * W_ROW_BYTES + b, p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24));
            }
        uint32_t abuf = bfm.rnd(0, 1), a0 = bfm.rnd(0, A_BYTES / 4 - 1) * 4, alen = bfm.rnd(4, 256) & ~3u;
        for (uint32_t i = a0; i < a0 + alen && i < A_BYTES; i++)
            m.a[abuf * A_BYTES + i] = mode == 0 ? 0x80 : mode == 1 ? 0x7F : bfm.rnd(0, 255);
        for (uint32_t i = a0; i < a0 + alen && i < A_BYTES; i += 4) {
            const uint8_t* p = &m.a[abuf * A_BYTES + i];
            bfm.write(OFF_ACT0 + abuf * A_BYTES + i, p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24));
        }
        for (int i = 0; i < N_MAX; i++) {
            int bm = bfm.rnd(0, 9);
            m.b[i] = bm == 0 ? INT32_MAX - (int32_t)bfm.rnd(0, 100000) : bm == 1 ? INT32_MIN + (int32_t)bfm.rnd(0, 100000)
                   : bm < 5 ? (int32_t)bfm.rnd(0, 0xFFFFFFFF) : (int32_t)bfm.rnd(0, 2000) - 1000;
            bfm.write(OFF_BIAS + 4 * i, (uint32_t)m.b[i]);
        }

        Cmd c;
        int kb = bfm.rnd(0, 9);
        c.k = kb == 0 ? 0 : kb == 1 ? bfm.rnd(1, 7) : kb == 2 ? A_BYTES : kb < 6 ? bfm.rnd(1, 64) : bfm.rnd(1, A_BYTES);
        int nb = bfm.rnd(0, 9);
        c.n = nb == 0 ? 0 : nb == 1 ? bfm.rnd(1, 7) : nb == 2 ? N_MAX : nb < 6 ? 8 * bfm.rnd(1, 8) : bfm.rnd(1, N_MAX);
        c.wbase = bfm.chance(15) ? bfm.rnd(W_ROWS - 40, W_ROWS - 1) : bfm.rnd(0, W_ROWS - 1);
        c.flags = (bfm.chance(70) ? F_BIAS_EN : 0) | (bfm.chance(50) ? F_RELU : 0) | (bfm.chance(60) ? F_ACT_WB : 0)
                | (bfm.chance(50) ? F_ACT_SRC : 0) | (bfm.chance(50) ? F_ACT_DST : 0)
                | ((bfm.chance(30) ? 0 : bfm.rnd(0, 31)) << F_SHIFT_LSB);
        char tag[32]; snprintf(tag, sizeof tag, "T5.%u", it);
        run_and_check(bfm, m, c, tag);
        if (g_fail > 20) { printf("too many failures, stopping\n"); break; }
    }

    // ── T6: FIFO full / drop / count, queued commands ─────────────────────
    printf("T6: command FIFO\n");
    {
        bfm.write(REG_CTRL, 2);                        // SOFT_RESET
        bfm.idle(2);
        CHECK(bfm.read(REG_CMDCNT) == 0 && bfm.read(REG_BUSYCYC) == 0, "SOFT_RESET must clear counters");
        Cmd big; big.k = A_BYTES; big.n = N_MAX; big.wbase = 0; big.flags = F_BIAS_EN;   // ~1200 cycles each
        std::vector<Trace> traces;
        uint32_t busy0 = bfm.read(REG_BUSYCYC);
        uint32_t st_full = 0, resp_drop = 0;
        for (int i = 0; i < CMD_DEPTH + 2; i++) {
            Trace t; run(m, big, t); traces.push_back(t);   // model: every accepted push executes
            bfm.write(REG_K, big.k); bfm.write(REG_N, big.n); bfm.write(REG_WBASE, big.wbase); bfm.write(REG_FLAGS, big.flags);
            uint32_t r = bfm.write(REG_CTRL, 1);
            uint32_t s = bfm.status();
            if (s & ST_FIFO_FULL) st_full = 1;
            if (r == 2) { resp_drop++; traces.pop_back(); m = m; }
        }
        // the engine pops one immediately, so 4 in the FIFO + 1 running = 5 accepted, 1 dropped
        CHECK(resp_drop >= 1, "at least one push must be dropped with SLVERR (got %u)", resp_drop);
        CHECK(st_full, "FIFO_FULL never observed");
        CHECK(bfm.status() & ST_CMD_DROPPED, "CMD_DROPPED sticky not set");
        bfm.cov.hit("fifo.push_when_full");
        bfm.wait_done(400000);
        uint32_t cnt = bfm.read(REG_CMDCNT);
        CHECK(cnt == CMD_DEPTH + 2 - resp_drop, "CMD_COUNT=%u, expected %u", cnt, CMD_DEPTH + 2 - resp_drop);
        uint32_t busy1 = bfm.read(REG_BUSYCYC);
        CHECK(busy1 - busy0 == cnt * busy_cycles(big), "queued BUSY_CYC %u vs model %u", busy1 - busy0, cnt * busy_cycles(big));
        // all commands were identical and idempotent, so final memories = model
        verify_bytes(bfm, OFF_RESULT, (const uint8_t*)m.r, sizeof(m.r), "RESULT(after queue)");
        bfm.write(REG_STATUS, ST_CMD_DROPPED);
        CHECK(!(bfm.status() & ST_CMD_DROPPED), "CMD_DROPPED W1C failed");
    }

    // ── T7: SOFT_RESET mid-command ────────────────────────────────────────
    printf("T7: soft reset mid-command\n");
    {
        Cmd big; big.k = A_BYTES; big.n = N_MAX; big.flags = 0;
        push_cmd(bfm, big);
        bfm.idle(50);
        CHECK(bfm.status() & ST_BUSY, "should be busy");
        bfm.write(REG_CTRL, 2);
        bfm.idle(2);
        uint32_t s = bfm.status();
        CHECK((s & ST_BUSY) == 0 && st_state(s) == 0 && (s & ST_FIFO_EMPTY), "after SOFT_RESET STATUS=0x%08x", s);
        bfm.cov.hit("fifo.flushed_by_soft_reset");
        Cmd small; small.k = 16; small.n = 8; small.flags = F_BIAS_EN | F_RELU;
        run_and_check(bfm, m, small, "T7.after");
    }

    // ── T8: IRQ line ──────────────────────────────────────────────────────
    printf("T8: irq\n");
    {
        bfm.write(REG_CTRL, 0x10);           // IRQ_EN
        CHECK(top->irq_o == 1, "irq_o should follow DONE&IRQ_EN");
        bfm.write(REG_STATUS, ST_DONE);
        CHECK(top->irq_o == 0, "irq_o should drop when DONE cleared");
        bfm.write(REG_CTRL, 0x00);
    }

    bfm.cov.report();
    printf("\n=== RESULT ===\n%s (%d failures, %llu cycles)\n", g_fail ? "FAIL" : "PASS", g_fail, (unsigned long long)bfm.cyc);
    top->final();
    delete top;
    return g_fail ? 1 : 0;
}
