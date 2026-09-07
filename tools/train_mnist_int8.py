#!/usr/bin/env python3
"""
train_mnist_int8.py — numpy-only trainer + post-training quantiser for the
Phase-4 MAC accelerator's MNIST demo.

Produces the *hardcoded* weight arrays the bare-metal driver
(tests/mnist_accel.c) links against, plus a golden vector for the Verilator
SoC harness (sim_mac_soc.cpp):

    tests/mnist_weights.h    int8 W1[HID][784], int32 B1[HID], int8 W2[10][HID],
                             int32 B2[10], SHIFT1, one test image + its label and
                             the exact int32 logits the integer pipeline produces
    tests/mnist_golden.txt   "label  logit0 .. logit9  hid0 .. hid{HID-1}"

Network: 784 -> HID (ReLU) -> 10, trained in fp32 with plain SGD+momentum.

Quantisation (mirrors mac_accel.v bit for bit):
    a0[k]  = round(pixel[k] * 127 / 255)                          int8, 0..127
    qW1    = round(W1 / sW1),  sW1 = max|W1| / 127                int8
    qB1    = round(B1 / (sW1 * sA0)),  sA0 = 1/127                int32
    acc1   = qB1 + sum_k qW1·a0                                    int32 (HW layer 1)
    a1     = sat8( relu( acc1 >> SHIFT1 ) )                        int8  (HW ACT_WB)
    qW2    = round(W2 / sW2),  sW2 = max|W2| / 127                int8
    qB2    = round(B2 / (sW2 * sA1)),  sA1 = sW1 * sA0 * 2^SHIFT1  int32
    logits = qB2 + sum_j qW2·a1                                    int32 (HW layer 2)
SHIFT1 is chosen so the largest post-ReLU acc1 seen on a calibration set
lands just inside int8 (the HW shift is arithmetic, no rounding, exactly
like `acc >>> sh` in mac_accel.v's requant()).

Usage:  python3 tools/train_mnist_int8.py [--hid 32] [--epochs 5] [--img 0]
"""
import argparse, gzip, os, struct, sys, urllib.request
import numpy as np

MIRRORS = [
    "https://ossci-datasets.s3.amazonaws.com/mnist/",
    "https://storage.googleapis.com/cvdf-datasets/mnist/",
]
FILES = {
    "train_x": "train-images-idx3-ubyte.gz",
    "train_y": "train-labels-idx1-ubyte.gz",
    "test_x":  "t10k-images-idx3-ubyte.gz",
    "test_y":  "t10k-labels-idx1-ubyte.gz",
}

def fetch(name, cache):
    path = os.path.join(cache, name)
    if os.path.exists(path):
        return path
    os.makedirs(cache, exist_ok=True)
    for m in MIRRORS:
        try:
            print(f"  downloading {m}{name}")
            urllib.request.urlretrieve(m + name, path)
            return path
        except Exception as e:  # noqa
            print(f"    failed: {e}")
    sys.exit("could not download MNIST")

def load_images(path):
    with gzip.open(path, "rb") as f:
        _, n, r, c = struct.unpack(">IIII", f.read(16))
        return np.frombuffer(f.read(), dtype=np.uint8).reshape(n, r * c)

def load_labels(path):
    with gzip.open(path, "rb") as f:
        _, n = struct.unpack(">II", f.read(8))
        return np.frombuffer(f.read(), dtype=np.uint8)

# ── integer forward pass, identical to the RTL/driver arithmetic ──────────
def sat8(x):
    return np.clip(x, -128, 127).astype(np.int8)

def int_forward(a0, qW1, qB1, qW2, qB2, shift1, relu=True):
    """a0: (B,784) int8 -> (acc1 int32, a1 int8, logits int32). Uses int64
    internally so Python never wraps; the HW can't wrap either for MNIST
    (|acc| < 784*127*128)."""
    acc1 = qB1.astype(np.int64)[None, :] + a0.astype(np.int64) @ qW1.astype(np.int64).T
    s = acc1 >> shift1                     # numpy >> on int64 is arithmetic
    if relu:
        s = np.maximum(s, 0)
    a1 = sat8(s)
    logits = qB2.astype(np.int64)[None, :] + a1.astype(np.int64) @ qW2.astype(np.int64).T
    return acc1.astype(np.int32), a1, logits.astype(np.int32)

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--hid", type=int, default=32)
    ap.add_argument("--epochs", type=int, default=6)
    ap.add_argument("--lr", type=float, default=0.05)
    ap.add_argument("--batch", type=int, default=64)
    ap.add_argument("--img", type=int, default=0, help="test-set index of the demo image")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--cache", default=os.path.join(os.path.dirname(__file__), "mnist_data"))
    ap.add_argument("--out-h", default=os.path.join(os.path.dirname(__file__), "..", "tests", "mnist_weights.h"))
    ap.add_argument("--out-golden", default=os.path.join(os.path.dirname(__file__), "..", "tests", "mnist_golden.txt"))
    args = ap.parse_args()
    rng = np.random.default_rng(args.seed)

    print("MNIST:")
    tx = load_images(fetch(FILES["train_x"], args.cache)).astype(np.float32) / 255.0
    ty = load_labels(fetch(FILES["train_y"], args.cache))
    vx = load_images(fetch(FILES["test_x"], args.cache))          # keep uint8 for the demo image
    vy = load_labels(fetch(FILES["test_y"], args.cache))
    vxf = vx.astype(np.float32) / 255.0

    H, IN, OUT = args.hid, 784, 10
    W1 = rng.normal(0, np.sqrt(2.0 / IN), (H, IN)).astype(np.float32); B1 = np.zeros(H, np.float32)
    W2 = rng.normal(0, np.sqrt(2.0 / H), (OUT, H)).astype(np.float32); B2 = np.zeros(OUT, np.float32)
    vW1 = np.zeros_like(W1); vB1 = np.zeros_like(B1); vW2 = np.zeros_like(W2); vB2 = np.zeros_like(B2)
    mom = 0.9

    def fwd(x):
        h = x @ W1.T + B1
        hr = np.maximum(h, 0)
        return h, hr, hr @ W2.T + B2

    print(f"training 784-{H}-10, {args.epochs} epochs, lr={args.lr}")
    n = tx.shape[0]
    for ep in range(args.epochs):
        perm = rng.permutation(n)
        for i in range(0, n, args.batch):
            idx = perm[i:i + args.batch]
            x, y = tx[idx], ty[idx]
            h, hr, z = fwd(x)
            z = z - z.max(axis=1, keepdims=True)
            p = np.exp(z); p /= p.sum(axis=1, keepdims=True)
            p[np.arange(len(y)), y] -= 1.0
            p /= len(y)
            gW2 = p.T @ hr; gB2 = p.sum(0)
            gh = (p @ W2) * (h > 0)
            gW1 = gh.T @ x; gB1 = gh.sum(0)
            for P, G, V in ((W1, gW1, vW1), (B1, gB1, vB1), (W2, gW2, vW2), (B2, gB2, vB2)):
                V *= mom; V -= args.lr * G; P += V
        acc = (fwd(vxf)[2].argmax(1) == vy).mean()
        print(f"  epoch {ep + 1}: fp32 test accuracy {acc * 100:.2f}%")

    # ── quantise ─────────────────────────────────────────────────────────
    sA0 = 1.0 / 127.0
    sW1 = np.abs(W1).max() / 127.0
    qW1 = np.rint(W1 / sW1).astype(np.int8)
    qB1 = np.rint(B1 / (sW1 * sA0)).astype(np.int32)
    a0_calib = np.rint(tx[:2000] * 127).astype(np.int8)
    acc1 = qB1.astype(np.int64)[None, :] + a0_calib.astype(np.int64) @ qW1.astype(np.int64).T
    peak = max(int(np.maximum(acc1, 0).max()), 1)
    shift1 = max(0, int(np.ceil(np.log2(peak / 127.0))))
    sA1 = sW1 * sA0 * (2 ** shift1)
    sW2 = np.abs(W2).max() / 127.0
    qW2 = np.rint(W2 / sW2).astype(np.int8)
    qB2 = np.rint(B2 / (sW2 * sA1)).astype(np.int32)
    print(f"quantised: sW1={sW1:.5f} sW2={sW2:.5f} SHIFT1={shift1} (peak acc1 {peak})")

    a0_test = np.rint(vx.astype(np.float32) * 127.0 / 255.0).astype(np.int8)
    _, _, lg = int_forward(a0_test, qW1, qB1, qW2, qB2, shift1)
    qacc = (lg.argmax(1) == vy).mean()
    print(f"int8 pipeline test accuracy: {qacc * 100:.2f}%")

    # ── demo image ───────────────────────────────────────────────────────
    img = a0_test[args.img]
    label = int(vy[args.img])
    acc1_i, a1_i, lg_i = int_forward(img[None, :], qW1, qB1, qW2, qB2, shift1)
    acc1_i, a1_i, lg_i = acc1_i[0], a1_i[0], lg_i[0]
    print(f"demo image #{args.img}: label {label}, int8 argmax {int(lg_i.argmax())}, logits {lg_i.tolist()}")

    # ── emit ─────────────────────────────────────────────────────────────
    def carr(name, ctype, arr, per_line=16):
        flat = np.asarray(arr).reshape(-1)
        dims = "".join(f"[{d}]" for d in np.asarray(arr).shape)
        out = [f"static const {ctype} {name}{dims} = {{"]
        for i in range(0, len(flat), per_line):
            out.append("    " + ", ".join(str(int(v)) for v in flat[i:i + per_line]) + ",")
        out.append("};")
        return "\n".join(out)

    hdr = f"""/* Generated by tools/train_mnist_int8.py — do not edit.
 *
 * 784-{H}-10 MLP, int8 weights / int32 bias, post-training quantised.
 *   fp32 test accuracy : {acc * 100:.2f}%
 *   int8 test accuracy : {qacc * 100:.2f}%   (exact integer pipeline, see script)
 *   sW1={sW1:.6f} sW2={sW2:.6f} sA0=1/127 SHIFT1={shift1}
 *
 * Layout: natural [out][in] row-major.  tests/mnist_accel.c re-tiles W1/W2
 * into the accelerator's tile-major weight-SRAM layout on the fly while it
 * loads them (see mac_accel.v header) — it does NOT store a second copy.
 */
#ifndef MNIST_WEIGHTS_H
#define MNIST_WEIGHTS_H
#include "mac_types.h"

#define MNIST_IN      {IN}
#define MNIST_HID     {H}
#define MNIST_OUT     {OUT}
#define MNIST_SHIFT1  {shift1}
#define MNIST_IMG_INDEX {args.img}
#define MNIST_IMG_LABEL {label}

{carr("mnist_w1", "int8_t", qW1, 28)}

{carr("mnist_b1", "int32_t", qB1, 8)}

{carr("mnist_w2", "int8_t", qW2, 16)}

{carr("mnist_b2", "int32_t", qB2, 10)}

/* test image, already quantised to a0 = round(pixel*127/255) */
{carr("mnist_img", "int8_t", img, 28)}

/* what the exact integer pipeline produces for mnist_img */
{carr("mnist_expect_h1", "int32_t", acc1_i, 8)}

{carr("mnist_expect_logits", "int32_t", lg_i, 10)}

#endif /* MNIST_WEIGHTS_H */
"""
    os.makedirs(os.path.dirname(os.path.abspath(args.out_h)), exist_ok=True)
    with open(args.out_h, "w") as f:
        f.write(hdr)
    with open(args.out_golden, "w") as f:
        f.write(f"{label} " + " ".join(str(int(v)) for v in lg_i) + " " +
                " ".join(str(int(v)) for v in acc1_i) + "\n")
    print(f"wrote {os.path.normpath(args.out_h)} and {os.path.normpath(args.out_golden)}")

if __name__ == "__main__":
    main()
