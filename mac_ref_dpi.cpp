// mac_ref_dpi.cpp — DPI-C shim exposing mac_ref.h to tb_mac_accel.sv.
//
// Scalar-only API (no open arrays) so it works on every DPI implementation:
// the SV testbench mirrors each AXI write it performs into the C++ shadow
// memories with mac_ref_write(), runs the model with mac_ref_run(), then
// pulls the predicted result-write trace back one entry at a time.
//
// Compile alongside the testbench, e.g.
//   vcs  -sverilog tb_mac_accel.sv mac_pe.v mac_array.v mac_accel.v mac_ref_dpi.cpp
//   xrun -sv       tb_mac_accel.sv mac_pe.v mac_array.v mac_accel.v mac_ref_dpi.cpp
//   vlog ... ; vsim -dpicpppath g++ -sv_lib mac_ref_dpi
#include "mac_ref.h"
#include <cstdint>
#include <cstring>

using namespace macref;

static Mem   g_mem;
static Trace g_trace;
static Cmd   g_cmd;

extern "C" {

// Mirror one 32-bit strobed write at `offset` (byte offset within the
// 64 KB window) into the shadow memories.  Returns 1 if the address is a
// memory (i.e. the write should be mirrored), 0 for registers/holes.
int mac_ref_write(int offset, int data, int strb) {
    uint32_t off = (uint32_t)offset;
    uint8_t* base = nullptr; uint32_t rel = 0, lim = 0;
    if (off & 0x8000)                        { base = g_mem.w;           rel = off - OFF_WEIGHT; lim = sizeof(g_mem.w); }
    else if ((off >> 12) == 1 && !(off & 0x800)) { base = g_mem.a;       rel = off - OFF_ACT0;   lim = sizeof(g_mem.a); }
    else if ((off >> 12) == 3)               { base = (uint8_t*)g_mem.b; rel = off - OFF_BIAS;   lim = sizeof(g_mem.b); }
    else return 0;
    rel &= ~3u;
    if (rel + 4 > lim) return 0;
    for (int b = 0; b < 4; b++)
        if (strb & (1 << b)) base[rel + b] = (uint8_t)(data >> (8 * b));
    return 1;
}

// Expected 32-bit read-back value for any memory address.
int mac_ref_read(int offset) {
    uint32_t off = (uint32_t)offset & ~3u;
    const uint8_t* p = nullptr;
    if (off & 0x8000)                             p = g_mem.w + (off - OFF_WEIGHT);
    else if ((off >> 12) == 1 && !(off & 0x800))  p = g_mem.a + (off - OFF_ACT0);
    else if ((off >> 12) == 2)                    p = (const uint8_t*)g_mem.r + ((off - OFF_RESULT) & (sizeof(g_mem.r) - 1));
    else if ((off >> 12) == 3)                    p = (const uint8_t*)g_mem.b + ((off - OFF_BIAS) & (sizeof(g_mem.b) - 1));
    else return 0;
    return (int)(p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24));
}

// Run one command; returns the cycle-exact BUSY_CYC occupancy.
int mac_ref_run(int k, int n, int wbase, int flags) {
    g_cmd.k = k; g_cmd.n = n; g_cmd.wbase = wbase; g_cmd.flags = flags;
    run(g_mem, g_cmd, g_trace);
    return (int)g_trace.busy_cycles;
}

int mac_ref_num_writes()      { return (int)g_trace.writes.size(); }
int mac_ref_write_idx(int i)  { return (int)g_trace.writes[i].idx; }
int mac_ref_write_val(int i)  { return (int)g_trace.writes[i].val; }
int mac_ref_write_tile(int i) { return (int)g_trace.writes[i].tile; }
int mac_ref_write_row(int i)  { return (int)g_trace.writes[i].row; }
int mac_ref_ovf()             { return g_trace.ovf ? 1 : 0; }
int mac_ref_chunks()          { return (int)g_cmd.chunks(); }
int mac_ref_busy_cycles(int k, int n, int wbase, int flags) {
    Cmd c; c.k = k; c.n = n; c.wbase = wbase; c.flags = flags;
    return (int)busy_cycles(c);
}
void mac_ref_reset() { g_mem = Mem(); g_trace = Trace(); }

} // extern "C"
