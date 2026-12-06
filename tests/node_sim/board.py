"""Simulated board (test of the node service off the board): COUNTER in real time, PPS, l_clk, PL log, WTE, safety,
signal path WTE -> rx_bf. Faults driven by files in $SIM_DIR: pps_off, lclk_off, ilk_off."""
import os
import threading
import time
from pathlib import Path

import numpy as np

D = Path(os.environ.get("SIM_DIR", "/tmp/sim"))
FS = 15_625_000
PPS_PPM = 40e-6


class World:
    def __init__(self):
        self.l = threading.RLock()
        self.t0 = time.monotonic()
        self.frozen = 0.0          # samples lost during the losses of l_clk
        self.lclk_start = None
        self.c_last = 0
        self.log = []              # (ts, word)
        self.evt = []
        self.log_lost = 0
        self.tai = 0
        self.tai_load = None
        self.pps_latch = 0
        self.pps_period = 0
        self.pps_seen = False
        self.last_pps_c = None
        self.k_pps = 0
        self.lost = False
        self.lclk_latched = True   # set at start-up
        self.ilk_latched = False
        self.hpa_latched = False
        self.safety_ctrl = 0
        self.hpa_armed = False
        self.hpa_t = 0
        self.arm1 = False
        self.wte = None
        self.rxbf = None

    def lclk(self):
        return not (D / "lclk_off").exists()

    def counter(self):
        with self.l:
            now = time.monotonic()
            if not self.lclk():
                if self.lclk_start is None:
                    self.lclk_start = now
                    self.lclk_latched = True
                return self.c_last
            if self.lclk_start is not None:
                self.frozen += (now - self.lclk_start) * FS
                self.lclk_start = None
            c = int((now - self.t0) * FS - self.frozen)
            self.c_last = c
            self._pps(c)
            if self.wte:
                self.wte.advance(c)
            return c

    def _pps(self, c):
        per = FS * (1 + PPS_PPM)
        k = int(c / per)
        while self.k_pps < k:
            self.k_pps += 1
            cp = int(self.k_pps * per)
            if (D / "pps_off").exists():
                continue
            if self.last_pps_c is not None and cp - self.last_pps_c > 1.5 * FS:
                self.log.append((cp, 0 << 24 | 0x02 << 16))       # PPS_BACK
            self.pps_period = cp - self.last_pps_c if self.last_pps_c else 0
            self.last_pps_c = cp
            self.pps_latch = cp
            self.pps_seen = True
            if self.tai_load is not None:
                self.tai, self.tai_load = self.tai_load, None
            else:
                self.tai += 1
        if self.last_pps_c is not None and c - self.last_pps_c > 1.5 * FS and not self.lost:
            self.lost = True
            self.log.append((self.last_pps_c + int(1.5 * FS), 0x81 << 16))   # PPS_LOST
        if self.last_pps_c is not None and c - self.last_pps_c <= 1.5 * FS:
            self.lost = False

    def missing(self, c):
        return self.last_pps_c is None or c - self.last_pps_c > 1.5 * FS

    def in_filter(self):
        f = D / "in_filter"
        return int(f.read_text()) if f.exists() else 100_000

    def ilk_raw(self):
        return (D / "ilk_off").exists()

    def safety_cut(self):
        """safe_out (cut of the WTE): the ILK cause is only latched after IN_FILTER cycles at stop."""
        f = D / "ilk_off"
        if f.exists() and time.time() - f.stat().st_mtime >= self.in_filter() / 1e8:
            self.ilk_latched = True
        return self.ilk_latched or not self.lclk() or self.safety_ctrl or self.lclk_latched


WORLD = World()


# ---------------------------------------------------------------------------------------------------
# Signal path: emission of the WTE (tables, chirp, CW; weight and delay of the channel set), channel TX v -> RX r
# (gain, phase, delay, low-pass, noise), RX correction and beam of rx_bf, quantization.

SCALE = 182.0                # RX counts for a full-scale TX emission
NOISE = 1.5                  # standard deviation of the RX noise per component (counts)
DMA_LATENCY = 0.002          # s between the end of a window and its availability in the DMA


def channel():
    """{(v, r): (complex gain, delay in samples)}: direct cables, small cross-talk."""
    lo = 37.0
    e = lambda db, deg: 10 ** (db / 20) * np.exp(1j * np.radians(deg + lo))
    t11, t22 = 39.62, 39.62 + 0.00925
    return {(1, 1): (e(0, 0), t11), (2, 2): (e(1.07, 158.99), t22), (1, 2): (e(-45, 20), t11),
            (2, 1): (e(-45, 80), t22)}


def low_pass(f):
    bw, roll = 6.0e6, 1.0e6
    a = np.abs(f)
    return np.where(a < bw - roll, 1.0, np.where(a < bw + roll, 0.5 * (1 + np.cos(np.pi * (a - bw + roll) / (2 * roll))),
                                                0))


def s16(v):
    v = int(v) & 0xFFFF
    return v - 0x10000 if v & 0x8000 else v


def weight(m):
    return complex(s16(m >> 16), s16(m)) / 32768


def delay(m, int_bits=8):
    return (m & ((1 << int_bits) - 1)) + (m >> 8 & 0x3F) / 64


def emission(w, t0, n):
    """Signal of each TX channel at the output of the WTE (before the weight and delay of the set), dates t0 to
    t0 + n - 1: ({v: x}, {v: words of the set})."""
    out = {1: np.zeros(n, complex), 2: np.zeros(n, complex)}
    sets = {}
    for r in list(w.history):
        for d, f in r["pulses"]:
            a, b = max(d, t0), min(f, t0 + n)
            if a >= b:
                continue
            j = np.arange(a - d, b - d)
            s = r["slot"]
            typ = s[0] & 7
            for v in (1, 2):
                if not r["channels"] >> (v - 1) & 1:
                    continue
                if typ == 3:
                    m = s[v + 1]
                    start, length, loop = m & 0x7FFF, (m >> 15 & 0x7FFF) + 1, m >> 31
                    idx = start + (j % length if loop else j)
                    x = w.tab_c[idx % 32768] * ((j < length) | bool(loop))
                elif typ == 1:
                    inc0 = s[1] - (1 << 32) if s[1] & 1 << 31 else s[1]
                    slope = s[2] - (1 << 32) if s[2] & 1 << 31 else s[2]
                    x = np.exp(2j * np.pi * (inc0 * j + slope * j * (j - 1) / 2) / 2**32)
                elif typ == 0:
                    inc = s[1] - (1 << 32) if s[1] & 1 << 31 else s[1]
                    x = np.exp(2j * np.pi * inc * j / 2**32)
                else:
                    continue
                out[v][a - t0:b - t0] += x * r["amp"] / 32768
                sets.setdefault(v, r["cset_words"])
    return out, sets


def window_signal(win):
    """Elements (n × 4 int16) of an rx_bf window (decimation 1): M2 RX1, RX2 (raw or corrected), M1 beam."""
    M = WORLD
    margin = 512
    t0, n = win["t_open"] - margin, win["duration"] + 2 * margin
    x, sets = emission(M.wte, t0, n)
    f = np.fft.fftfreq(n, 1 / FS)
    lp = low_pass(f)
    X = {v: np.fft.fft(x[v]) for v in (1, 2)}
    rx = {}
    rng = np.random.default_rng(win["id"] * 7919 + int(win["t_open"]) % 100003)
    for r in (1, 2):
        Y = np.zeros(n, complex)
        for (v, rr), (g, tau) in channel().items():
            if rr != r or v not in sets:
                continue
            mj = sets[v]
            wv, dv = weight(mj[2 * (v - 1)]), delay(mj[2 * (v - 1) + 1])
            Y += X[v] * wv * g * SCALE * lp * np.exp(-2j * np.pi * f * (tau + dv) / FS)
        y = np.fft.ifft(Y) + NOISE * (rng.standard_normal(n) + 1j * rng.standard_normal(n))
        rx[r] = np.round(y.real) + 1j * np.round(y.imag)                   # ADC

    def corr(r):
        cw, cd = win["cal"][2 * (r - 1)], win["cal"][2 * (r - 1) + 1]
        return np.fft.ifft(np.fft.fft(rx[r]) * weight(cw) * np.exp(-2j * np.pi * f * delay(cd, 4) / FS))
    if win["mode"] == 2:
        v1, v2 = (corr(1), corr(2)) if win["raw_cal"] else (rx[1], rx[2])
        out = np.stack([v1.real, v1.imag, v2.real, v2.imag], 1)
    else:
        b = 0
        for r in (1, 2):
            if win["rx_mask"] >> (r - 1) & 1:
                mj = win["bset_words"]
                b = b + np.fft.ifft(np.fft.fft(corr(r)) * weight(mj[2 * (r - 1)])
                                    * np.exp(-2j * np.pi * f * delay(mj[2 * (r - 1) + 1]) / FS))
        b = b / 2
        out = np.stack([b.real, b.imag, np.zeros(n), np.zeros(n)], 1)
    out = np.clip(np.round(out), -32768, 32767).astype("<i2")
    return out[margin:margin + win["duration"]]
