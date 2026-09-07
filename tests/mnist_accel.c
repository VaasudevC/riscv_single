/*
 * mnist_accel.c — bare-metal orchestration + benchmark for the Phase-4 MAC
 * accelerator.  Runs one quantised-MNIST inference (784-32-10 MLP, weights
 * from tests/mnist_weights.h) two ways and prints both over the UART:
 *
 *   HW: load W1/W2 into the weight SRAM (tiled), bias into BIAS, image into
 *       ACT0; command 1 = layer 1 (K=784,N=32, bias+ReLU+requant, written
 *       back as int8 into ACT1); command 2 = layer 2 (K=32,N=10 from ACT1);
 *       read 10 int32 logits from RESULT.
 *   SW: the same integer arithmetic in plain C on the RISC-V core.
 *
 * Both must produce bit-identical logits (and both must match
 * mnist_expect_logits, which tools/train_mnist_int8.py computed in numpy).
 * Cycle counts come from the accelerator's own free-running CYCLE_LO
 * register (the core has no rdcycle CSR).  The harness sim_mac_soc.cpp
 * captures the UART text and checks the numbers against
 * tests/mnist_golden.txt.
 *
 * Layers are run back to back rather than queued in the command FIFO only
 * because both share the single BIAS SRAM (layer 2's bias must be loaded
 * after layer 1 has read its own).
 */
#include "mac_types.h"
#include "mac_accel.h"
#include "mnist_weights.h"

/* ── UART (README_p2.md: STATUS bit 0x02 is tx_busy; 0x08 is rx_overrun) ── */
#define UART_TX_DATA (*((volatile unsigned int *)0x10000000))
#define UART_STATUS  (*((volatile unsigned int *)0x10000008))

static void putc_(char c)
{
    while (UART_STATUS & 0x02) { }
    UART_TX_DATA = (unsigned int)c;
}
static void puts_(const char *s) { while (*s) putc_(*s++); }
/* Decimal print without div/rem: the core's ALU implements only the signed
 * DIV/REM of RV32M, and uint32_t arithmetic makes gcc emit DIVU/REMU, which
 * decode as garbage here (see README_p4.md, "Findings").  Repeated
 * subtraction over powers of ten needs neither. */
static void putd_(int32_t v)
{
    static const uint32_t pow10[10] = { 1000000000u, 100000000u, 10000000u, 1000000u,
                                        100000u, 10000u, 1000u, 100u, 10u, 1u };
    uint32_t u = v < 0 ? (uint32_t)(-(v + 1)) + 1u : (uint32_t)v;
    int started = 0;
    if (v < 0) putc_('-');
    for (int i = 0; i < 10; i++) {
        char d = '0';
        while (u >= pow10[i]) { u -= pow10[i]; d++; }
        if (d != '0' || started || i == 9) { putc_(d); started = 1; }
    }
}
static void putu_(uint32_t u) { putd_((int32_t)u); }

/* shift-subtract unsigned divide, same DIVU-avoidance reason as putd_ */
static uint32_t udiv_(uint32_t a, uint32_t b)
{
    uint32_t q = 0, r = 0;
    if (!b) return 0;
    for (int i = 31; i >= 0; i--) {
        r = (r << 1) | ((a >> i) & 1u);
        if (r >= b) { r -= b; q |= 1u << i; }
    }
    return q;
}

/* ── pure-software reference (identical integer arithmetic) ── */
static int8_t  sw_h1[MNIST_HID];
static int32_t sw_logits[MNIST_OUT];
static int32_t hw_logits[MNIST_OUT];

static int8_t sat8(int32_t v)
{
    if (v > 127) return 127;
    if (v < -128) return -128;
    return (int8_t)v;
}

static void sw_mlp(const int8_t *img)
{
    for (int n = 0; n < MNIST_HID; n++) {
        int32_t acc = mnist_b1[n];
        const int8_t *w = mnist_w1[n];
        for (int k = 0; k < MNIST_IN; k++)
            acc += (int32_t)w[k] * (int32_t)img[k];
        int32_t s = acc >> MNIST_SHIFT1;
        if (s < 0) s = 0;
        sw_h1[n] = sat8(s);
    }
    for (int n = 0; n < MNIST_OUT; n++) {
        int32_t acc = mnist_b2[n];
        for (int k = 0; k < MNIST_HID; k++)
            acc += (int32_t)mnist_w2[n][k] * (int32_t)sw_h1[k];
        sw_logits[n] = acc;
    }
}

static int argmax(const int32_t *v, int n)
{
    int best = 0;
    for (int i = 1; i < n; i++) if (v[i] > v[best]) best = i;
    return best;
}

int main(void)
{
    puts_("MAC accel MNIST demo\n");
    if (MAC_ID != MAC_ID_EXPECT) { puts_("FAIL: bad ID\n"); puts_("END\n"); while (1) { } }

    /* ── HW path ── */
    uint32_t t0 = MAC_CYCLE_LO;
    uint32_t rows1 = mac_load_weights(&mnist_w1[0][0], MNIST_HID, MNIST_IN, 0);
    uint32_t wbase2 = rows1;
    mac_load_weights(&mnist_w2[0][0], MNIST_OUT, MNIST_HID, wbase2);
    uint32_t t_w = MAC_CYCLE_LO - t0;

    t0 = MAC_CYCLE_LO;
    mac_load_bias(mnist_b1, MNIST_HID);
    mac_load_act(0, mnist_img, MNIST_IN);
    uint32_t t_in = MAC_CYCLE_LO - t0;

    t0 = MAC_CYCLE_LO;
    uint32_t busy0 = MAC_BUSY_CYC;
    mac_run(MNIST_IN, MNIST_HID, 0,
            MAC_F_BIAS_EN | MAC_F_RELU | MAC_F_ACT_WB | MAC_F_ACT_SRC(0) | MAC_F_ACT_DST(1) |
            MAC_F_SHIFT(MNIST_SHIFT1));
    mac_wait_done();
    uint32_t t_l1 = MAC_CYCLE_LO - t0;

    t0 = MAC_CYCLE_LO;
    mac_load_bias(mnist_b2, MNIST_OUT);
    mac_run(MNIST_HID, MNIST_OUT, wbase2, MAC_F_BIAS_EN | MAC_F_ACT_SRC(1));
    mac_wait_done();
    uint32_t t_l2  = MAC_CYCLE_LO - t0;
    uint32_t busy  = MAC_BUSY_CYC - busy0;

    t0 = MAC_CYCLE_LO;
    for (int n = 0; n < MNIST_OUT; n++) hw_logits[n] = mac_result(n);
    uint32_t t_rd = MAC_CYCLE_LO - t0;
    uint32_t t_hw = t_in + t_l1 + t_l2 + t_rd;   /* per-inference; weights load once */

    /* ── SW path ── */
    t0 = MAC_CYCLE_LO;
    sw_mlp(mnist_img);
    uint32_t t_sw = MAC_CYCLE_LO - t0;

    /* ── report ── */
    int ok = 1;
    puts_("HW logits:");
    for (int n = 0; n < MNIST_OUT; n++) { putc_(' '); putd_(hw_logits[n]); if (hw_logits[n] != mnist_expect_logits[n]) ok = 0; }
    puts_("\nSW logits:");
    for (int n = 0; n < MNIST_OUT; n++) { putc_(' '); putd_(sw_logits[n]); if (sw_logits[n] != mnist_expect_logits[n]) ok = 0; }
    puts_("\nHW hidden:");
    for (int n = 0; n < MNIST_HID; n++) { putc_(' '); putd_(mac_act_byte(1, n)); if (mac_act_byte(1, n) != sw_h1[n]) ok = 0; }
    putc_('\n');
    int hc = argmax(hw_logits, MNIST_OUT), sc = argmax(sw_logits, MNIST_OUT);
    puts_("class: hw="); putd_(hc); puts_(" sw="); putd_(sc); puts_(" label="); putd_(MNIST_IMG_LABEL); putc_('\n');
    if (hc != MNIST_IMG_LABEL || sc != MNIST_IMG_LABEL) ok = 0;
    if (MAC_STATUS & MAC_ST_OVF) { puts_("OVF set\n"); ok = 0; }

    puts_("cycles: weights="); putu_(t_w);
    puts_(" input="); putu_(t_in);
    puts_(" layer1="); putu_(t_l1);
    puts_(" layer2="); putu_(t_l2);
    puts_(" readback="); putu_(t_rd);
    puts_(" hw_total="); putu_(t_hw);
    puts_(" engine_busy="); putu_(busy);
    puts_(" sw="); putu_(t_sw);
    putc_('\n');
    {   /* one decimal place: ratio*10 via udiv_, then split without % */
        uint32_t r10 = udiv_(t_sw * 10u, t_hw), ri = udiv_(r10, 10u);
        uint32_t e10 = udiv_(t_sw * 10u, busy),  ei = udiv_(e10, 10u);
        puts_("speedup: x"); putu_(ri); putc_('.'); putu_(r10 - ri * 10u);
        puts_(" (engine-only x"); putu_(ei); putc_('.'); putu_(e10 - ei * 10u); puts_(")\n");
    }

    puts_(ok ? "PASS\n" : "FAIL\n");
    puts_("END\n");
    while (1) { }
    return 0;
}
