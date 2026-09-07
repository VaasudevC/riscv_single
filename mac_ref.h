// mac_ref.h — bit-accurate C++ reference model of mac_accel.v.
//
// Header-only so the same code is compiled into the Verilator harness
// (sim_mac_accel.cpp, sim_mac_soc.cpp) and into the DPI shim the
// SystemVerilog testbench imports (mac_ref_dpi.cpp).  It models exactly
// what the RTL does — including the things a "mathematical" model would
// get wrong:
//   * accumulation is chunk-wise: the COLS products of one chunk are summed
//     exactly (they fit in 2*DW+log2(COLS) bits), *then* added to the 32-bit
//     accumulator, and overflow is detected on that 32-bit add only;
//   * outputs are produced tile by tile (ROWS at a time), and ACT_WB writes
//     each tile's int8 results back into the activation SRAM *before* the
//     next tile reads its inputs — so if ACT_DST == ACT_SRC and K > ROWS the
//     later tiles see already-overwritten inputs, exactly as in hardware;
//   * K=0 streams one fully-masked chunk (acc = bias); N=0 stores nothing;
//   * weight-row indices wrap modulo W_ROWS;
//   * busy_cycles() is the cycle-exact FSM occupancy the scoreboard checks
//     against BUSY_CYC.
#pragma once
#include <cstdint>
#include <cstring>
#include <vector>

namespace macref {

constexpr int ROWS        = 8;
constexpr int COLS        = 8;
constexpr int W_ROWS      = 512;
constexpr int W_ROW_BYTES = ROWS * COLS;          // 64
constexpr int A_BYTES     = 1024;                 // per buffer
constexpr int N_MAX       = 64;
constexpr int CMD_DEPTH   = 4;

// CFG_FLAGS bits
constexpr uint32_t F_BIAS_EN = 1u << 0;
constexpr uint32_t F_RELU    = 1u << 1;
constexpr uint32_t F_ACT_WB  = 1u << 2;
constexpr uint32_t F_ACT_SRC = 1u << 3;
constexpr uint32_t F_ACT_DST = 1u << 4;
constexpr uint32_t F_SHIFT_LSB = 8;               // [12:8]

// Register offsets (byte) inside the 64 KB window
constexpr uint32_t REG_CTRL = 0x00, REG_STATUS = 0x04, REG_K = 0x08, REG_N = 0x0C,
                   REG_WBASE = 0x10, REG_FLAGS = 0x14, REG_CYC_LO = 0x18,
                   REG_CYC_HI = 0x1C, REG_BUSYCYC = 0x20, REG_ID = 0x24,
                   REG_CMDCNT = 0x28;
constexpr uint32_t OFF_ACT0 = 0x1000, OFF_ACT1 = 0x1400, OFF_RESULT = 0x2000,
                   OFF_BIAS = 0x3000, OFF_WEIGHT = 0x8000;
constexpr uint32_t ID_VALUE = 0xAC000000u | (ROWS << 16) | (COLS << 8) | 0x01;

// STATUS bits
constexpr uint32_t ST_BUSY = 1, ST_DONE = 2, ST_FIFO_EMPTY = 4, ST_FIFO_FULL = 8,
                   ST_OVF = 16, ST_CMD_DROPPED = 32;
inline uint32_t st_fifo_count(uint32_t s) { return (s >> 8) & 7; }
inline uint32_t st_state(uint32_t s)      { return (s >> 12) & 15; }

struct Cmd {
    uint32_t k = 0, n = 0, wbase = 0, flags = 0;
    unsigned shift()  const { return (flags >> F_SHIFT_LSB) & 31; }
    bool bias_en()    const { return flags & F_BIAS_EN; }
    bool relu()       const { return flags & F_RELU; }
    bool act_wb()     const { return flags & F_ACT_WB; }
    unsigned src()    const { return (flags & F_ACT_SRC) ? 1 : 0; }
    unsigned dst()    const { return (flags & F_ACT_DST) ? 1 : 0; }
    unsigned chunks() const { return k == 0 ? 1 : (k + COLS - 1) / COLS; }
    unsigned tiles()  const { return n == 0 ? 1 : (n + ROWS - 1) / ROWS; }
};

// Shadow of the four SRAMs, kept in sync with the DUT by the harness.
struct Mem {
    uint8_t  w[W_ROWS * W_ROW_BYTES];
    uint8_t  a[2 * A_BYTES];
    int32_t  b[N_MAX];
    int32_t  r[N_MAX];
    Mem() { std::memset(this, 0, sizeof(*this)); }
};

struct ResultWrite { uint32_t idx; int32_t val; unsigned tile, row; };

struct Trace {
    std::vector<ResultWrite> writes;   // in the exact order the RTL emits them
    bool     ovf = false;
    uint32_t busy_cycles = 0;
};

inline int8_t requant(int32_t acc, unsigned sh, bool relu) {
    int32_t s = acc >> sh;             // arithmetic on all sane compilers; matches >>> in RTL
    if (relu && s < 0) s = 0;
    if (s > 127) return 127;
    if (s < -128) return -128;
    return (int8_t)s;
}

// FSM occupancy per command: LOAD(1) + tiles*(TILE_INIT 1 + TILE_INIT2 1 +
// STREAM chunks + DRAIN 4 + STORE ROWS + NEXT 1).
inline uint32_t busy_cycles(const Cmd& c) {
    return 1 + c.tiles() * (2 + c.chunks() + 4 + ROWS + 1);
}

inline bool add_overflows(int32_t x, int32_t y) {
    int64_t s = (int64_t)x + (int64_t)y;
    return s > INT32_MAX || s < INT32_MIN;
}

// Execute one command against the shadow memories exactly as the RTL would.
inline void run(Mem& m, const Cmd& c, Trace& t) {
    const unsigned chunks = c.chunks(), tiles = c.tiles();
    t.writes.clear();
    t.ovf = false;
    t.busy_cycles = busy_cycles(c);
    const uint8_t* asrc = m.a + c.src() * A_BYTES;
    uint8_t*       adst = m.a + c.dst() * A_BYTES;

    for (unsigned tile = 0; tile < tiles; tile++) {
        int32_t acc[ROWS];
        for (int r = 0; r < ROWS; r++) {
            unsigned n = tile * ROWS + r;
            acc[r] = c.bias_en() ? m.b[n & (N_MAX - 1)] : 0;   // bmem[tile & 7] row, lane r
        }
        for (unsigned ch = 0; ch < chunks; ch++) {
            const uint8_t* wrow = m.w + ((c.wbase + tile * chunks + ch) % W_ROWS) * W_ROW_BYTES;
            unsigned valid_lanes = COLS;
            if (ch == chunks - 1) {
                if (c.k == 0)             valid_lanes = 0;
                else if (c.k % COLS != 0) valid_lanes = c.k % COLS;
            }
            for (int r = 0; r < ROWS; r++) {
                int32_t rowsum = 0;
                for (int col = 0; col < COLS; col++) {
                    if ((unsigned)col >= valid_lanes) continue;
                    int8_t w = (int8_t)wrow[r * COLS + col];
                    int8_t a = (int8_t)asrc[ch * COLS + col];
                    rowsum += (int32_t)w * (int32_t)a;
                }
                if (add_overflows(acc[r], rowsum)) t.ovf = true;
                acc[r] = (int32_t)((uint32_t)acc[r] + (uint32_t)rowsum);   // wrap like the RTL
            }
        }
        // STORE: r = 0..ROWS-1, in order
        for (int r = 0; r < ROWS; r++) {
            unsigned n = tile * ROWS + r;
            if (n >= c.n) continue;
            m.r[n] = acc[r];
            t.writes.push_back({n, acc[r], tile, (unsigned)r});
            if (c.act_wb()) adst[n] = (uint8_t)requant(acc[r], c.shift(), c.relu());
        }
    }
}

} // namespace macref
