#!/usr/bin/env python3
"""Fixed-point models of the PL blocks and generation of the testbench vectors."""
import argparse
import sys
from pathlib import Path
import numpy as np

SAMPLE_W = 16
WEIGHT_FRAC = 15
COEF_W = 18
COEF_FRAC = 17


def round_shift(x, s):
    """Round to nearest, then arithmetic shift right by s bits."""
    x = np.asarray(x, dtype=np.int64)
    if s == 0:
        return x
    return (x + (1 << (s - 1))) >> s


def saturate(x, w=SAMPLE_W):
    hi = (1 << (w - 1)) - 1
    return np.clip(np.asarray(x, dtype=np.int64), -hi - 1, hi)


def round_sat(x, s):
    return saturate(round_shift(x, s))


def half_sum(a, b):
    return round_shift(np.asarray(a, dtype=np.int64) + np.asarray(b, dtype=np.int64), 1)


def quant_coef(c):
    """Only float-to-integer conversion: coefficients in Q1.17."""
    return saturate(np.rint(np.asarray(c) * (1 << COEF_FRAC)).astype(np.int64), COEF_W)


def write_vectors(out, stim, expected):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    np.savetxt(out / "stim.txt", stim, fmt="%d")
    np.savetxt(out / "expected.txt", expected, fmt="%d")


def check():
    """Reference values of the arithmetic conventions."""
    cases = [
        (round_shift(3, 1), 2), (round_shift(1, 1), 1), (round_shift(-1, 1), 0),
        (round_shift(-2, 1), -1), (round_shift(-3, 1), -1),
        (saturate(40000), 32767), (saturate(-40000), -32768), (saturate(1234), 1234),
        (half_sum(32767, 32767), 32767), (half_sum(-32768, -32768), -32768),
    ]
    for i, (got, expected) in enumerate(cases):
        if int(got) != expected:
            print(f"case {i}: {int(got)} instead of {expected}")
            return 1
    print("ok")
    return 0


def complex_mult(a_i, a_q, w_i, w_q):
    a_i, a_q, w_i, w_q = (np.asarray(v, dtype=np.int64) for v in (a_i, a_q, w_i, w_q))
    re = a_i * w_i - a_q * w_q
    im = a_i * w_q + a_q * w_i
    return round_sat(re, WEIGHT_FRAC), round_sat(im, WEIGHT_FRAC)


def vectors_complex_mult(rng, n):
    corners = np.array([-32768, -1, 0, 1, 32767], dtype=np.int64)
    grid = np.stack(np.meshgrid(*[corners] * 4, indexing="ij"), axis=-1).reshape(-1, 4)
    rand = rng.integers(-32768, 32768, size=(n, 4), dtype=np.int64)
    stim = np.vstack([grid, rand])
    return stim, np.stack(complex_mult(*stim.T), axis=1)


# Each block added here: BLOCKS["name"] = function(rng, n) -> (stim, expected)
BLOCKS = {"complex_mult": vectors_complex_mult}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("block", nargs="?")
    p.add_argument("-o", "--out")
    p.add_argument("--n", type=int, default=100_000)
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--check", action="store_true")
    a = p.parse_args()
    if a.check:
        return check()
    if a.block not in BLOCKS or not a.out:
        print(f"unknown block or missing -o; blocks: {sorted(BLOCKS)}", file=sys.stderr)
        return 2
    stim, expected = BLOCKS[a.block](np.random.default_rng(a.seed), a.n)
    write_vectors(a.out, stim, expected)
    return 0


if __name__ == "__main__":
    sys.exit(main())
