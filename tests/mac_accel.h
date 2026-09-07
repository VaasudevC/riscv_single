/*
 * mac_accel.h — bare-metal driver for the Phase-4 AXI4-Lite MAC accelerator
 * (mac_accel.v @ 0x2000_0000 on Tier 1, see riscv_axi_system.v).
 *
 * Every macro below is a direct transcription of mac_accel.v's register
 * file / address map (its header comment is the authoritative spec).  No
 * libc: RV32IM, -nostdlib, everything is volatile MMIO.
 */
#ifndef MAC_ACCEL_H
#define MAC_ACCEL_H
#include "mac_types.h"

#define MAC_BASE        0x20000000u
#define MAC_REG(off)    (*(volatile uint32_t *)(MAC_BASE + (off)))

/* ── registers (byte offsets) ── */
#define MAC_CTRL        MAC_REG(0x00)
#define MAC_STATUS      MAC_REG(0x04)
#define MAC_CFG_K       MAC_REG(0x08)
#define MAC_CFG_N       MAC_REG(0x0C)
#define MAC_CFG_WBASE   MAC_REG(0x10)
#define MAC_CFG_FLAGS   MAC_REG(0x14)
#define MAC_CYCLE_LO    MAC_REG(0x18)
#define MAC_CYCLE_HI    MAC_REG(0x1C)
#define MAC_BUSY_CYC    MAC_REG(0x20)
#define MAC_ID          MAC_REG(0x24)
#define MAC_CMD_COUNT   MAC_REG(0x28)

/* CTRL bits */
#define MAC_CTRL_START      (1u << 0)   /* push {K,N,WBASE,FLAGS} into the command FIFO */
#define MAC_CTRL_SOFT_RESET (1u << 1)
#define MAC_CTRL_IRQ_EN     (1u << 4)

/* STATUS bits */
#define MAC_ST_BUSY         (1u << 0)
#define MAC_ST_DONE         (1u << 1)   /* W1C */
#define MAC_ST_FIFO_EMPTY   (1u << 2)
#define MAC_ST_FIFO_FULL    (1u << 3)
#define MAC_ST_OVF          (1u << 4)   /* W1C, sticky accumulator overflow */
#define MAC_ST_CMD_DROPPED  (1u << 5)   /* W1C */
#define MAC_ST_FIFO_COUNT(s) (((s) >> 8) & 7u)
#define MAC_ST_STATE(s)      (((s) >> 12) & 15u)

/* CFG_FLAGS bits */
#define MAC_F_BIAS_EN       (1u << 0)
#define MAC_F_RELU          (1u << 1)
#define MAC_F_ACT_WB        (1u << 2)   /* write sat8(relu(acc>>SHIFT)) into ACT[DST][n] */
#define MAC_F_ACT_SRC(b)    ((uint32_t)((b) & 1) << 3)
#define MAC_F_ACT_DST(b)    ((uint32_t)((b) & 1) << 4)
#define MAC_F_SHIFT(s)      ((uint32_t)((s) & 31) << 8)

/* ── memories (byte addresses) ── */
#define MAC_ACT_BASE(buf)   (MAC_BASE + 0x1000u + ((uint32_t)(buf) << 10))  /* 1 KB int8 each */
#define MAC_RESULT_BASE     (MAC_BASE + 0x2000u)   /* int32[64], read-only */
#define MAC_BIAS_BASE       (MAC_BASE + 0x3000u)   /* int32[64] */
#define MAC_WEIGHT_BASE     (MAC_BASE + 0x8000u)   /* 512 rows x 64 B */

#define MAC_ROWS            8
#define MAC_COLS            8
#define MAC_W_ROW_BYTES     (MAC_ROWS * MAC_COLS)  /* 64 */
#define MAC_ID_EXPECT       0xAC080801u            /* {0xAC, ROWS=8, COLS=8, v1} */

#define MAC_CHUNKS(K)       (((K) + MAC_COLS - 1) / MAC_COLS)
#define MAC_TILES(N)        (((N) + MAC_ROWS - 1) / MAC_ROWS)
/* weight-SRAM rows one K×N layer occupies */
#define MAC_LAYER_ROWS(K,N) (MAC_TILES(N) * MAC_CHUNKS(K))

static inline uint32_t mac_pack4(const int8_t *p, int avail)
{
    uint32_t w = 0;
    for (int j = 0; j < 4; j++)
        if (j < avail) w |= (uint32_t)(uint8_t)p[j] << (8 * j);
    return w;
}

/*
 * Load a natural row-major W[N][K] int8 matrix into the weight SRAM in the
 * accelerator's tile-major layout, starting at SRAM row `wbase`:
 *     row(t, c) = wbase + t*CH + c,     CH = ceil(K/8)
 *     byte (r*8 + col) of that row = W[8t + r][8c + col]   (0 where out of range)
 * Returns the number of rows written (= MAC_LAYER_ROWS(K, N)).
 * Only 32-bit stores are used (16 per row: word h = row r = h/2, cols (h&1)*4..+3).
 */
static inline uint32_t mac_load_weights(const int8_t *W, uint32_t N, uint32_t K, uint32_t wbase)
{
    const uint32_t CH = MAC_CHUNKS(K), T = MAC_TILES(N);
    volatile uint32_t *dst = (volatile uint32_t *)(MAC_WEIGHT_BASE + wbase * MAC_W_ROW_BYTES);
    for (uint32_t t = 0; t < T; t++) {
        for (uint32_t c = 0; c < CH; c++) {
            for (uint32_t r = 0; r < MAC_ROWS; r++) {
                uint32_t n = t * MAC_ROWS + r;
                for (uint32_t h = 0; h < 2; h++) {
                    uint32_t k0 = c * MAC_COLS + h * 4;
                    uint32_t w = 0;
                    if (n < N && k0 < K)
                        w = mac_pack4(&W[n * K + k0], (int)(K - k0));
                    *dst++ = w;
                }
            }
        }
    }
    return T * CH;
}

static inline void mac_load_act(int buf, const int8_t *a, uint32_t K)
{
    volatile uint32_t *dst = (volatile uint32_t *)MAC_ACT_BASE(buf);
    for (uint32_t k = 0; k < K; k += 4)
        *dst++ = mac_pack4(&a[k], (int)(K - k));
}

static inline void mac_load_bias(const int32_t *b, uint32_t N)
{
    volatile uint32_t *dst = (volatile uint32_t *)MAC_BIAS_BASE;
    for (uint32_t n = 0; n < N; n++) dst[n] = (uint32_t)b[n];
}

/* Queue one command; sample CFG_* atomically at the START write. */
static inline void mac_run(uint32_t K, uint32_t N, uint32_t wbase, uint32_t flags)
{
    MAC_CFG_K     = K;
    MAC_CFG_N     = N;
    MAC_CFG_WBASE = wbase;
    MAC_CFG_FLAGS = flags;
    MAC_CTRL      = MAC_CTRL_START;
}

static inline void mac_wait_done(void)
{
    while (!(MAC_STATUS & MAC_ST_DONE)) { }
    MAC_STATUS = MAC_ST_DONE;            /* W1C */
}

static inline int32_t mac_result(uint32_t n)
{
    return (int32_t)(*(volatile uint32_t *)(MAC_RESULT_BASE + 4 * n));
}

static inline int8_t mac_act_byte(int buf, uint32_t idx)
{
    uint32_t w = *(volatile uint32_t *)(MAC_ACT_BASE(buf) + (idx & ~3u));
    return (int8_t)(w >> (8 * (idx & 3)));
}

#endif /* MAC_ACCEL_H */
