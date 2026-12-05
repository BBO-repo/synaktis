#!/usr/bin/env python3
"""Delays and equalizer of the WTE in simulation, from the tb_tx_wte testbench.

Usage: wte_delay_check.py FOLDER

FOLDER contains wte_scenario.txt ("measure" and "eqtest" lines) and wte_delays.txt (one line per sample:
date, I/Q of TX1 and TX2) written by the testbench, which sends 10 MHz chirps with programmed delays
(channel sets, t_frac) and a test equalizer on TX2.

Delay measurement: cross-spectrum S(f) = X(f) * conj(R(f)) of a pulse and of its reference, phase fitted
by least squares weighted by |R(f)|^2 over |f| <= B / 2: arg S = phi0 - 2 pi f tau, tau in samples, phi0 in
degrees. Error over the band: worst deviation from tau of the slopes fitted on 1 MHz sub-bands.
Equalizer response: H estimated per 0.5 MHz sub-band (sum X R* / sum |R|^2), compared with the
programmed FIR.
Exit code: 0 PASS, 1 FAIL, 2 missing data.
"""
import math
import sys
from pathlib import Path

import numpy as np

FS = 15_625_000
B = 10e6                     # band B
TS_LIMIT = 0.01              # delay error: < 1 % of Ts
EQ_DB_LIMIT, EQ_DEG_LIMIT = 0.1, 1.0
EQ_SUBBAND = 0.5e6           # sub-bands of the H estimate


def slope(x, r, fs=FS, b=B, nfft=None):
    """(tau in samples, phi0 in degrees, worst deviation of the 1 MHz sub-bands, f, S) between x and the
    reference r."""
    n = nfft or 1 << int(math.ceil(math.log2(len(x))) + 1)
    X, R = np.fft.fft(x, n), np.fft.fft(r, n)
    f = np.fft.fftfreq(n, 1 / fs)
    S = X * np.conj(R)
    m = np.abs(f) <= b / 2
    w = np.abs(R[m]) ** 2
    m &= np.abs(R) ** 2 > 1e-4 * np.max(np.abs(R) ** 2)
    w = np.abs(R[m]) ** 2
    ph = np.unwrap(np.angle(S[m][np.argsort(f[m])]))
    fsorted = np.sort(f[m])
    w = w[np.argsort(f[m])]
    A = np.stack([np.ones_like(fsorted), -2 * np.pi * fsorted / fs], axis=1)
    sol = np.linalg.lstsq(A * np.sqrt(w)[:, None], ph * np.sqrt(w), rcond=None)[0]
    phi0, tau = sol
    worst = 0.0
    for f0 in np.arange(-b / 2, b / 2, 1e6):
        s = (fsorted >= f0) & (fsorted < f0 + 1e6)
        if s.sum() < 8:
            continue
        sub = np.linalg.lstsq(A[s] * np.sqrt(w[s])[:, None], ph[s] * np.sqrt(w[s]), rcond=None)[0]
        worst = max(worst, abs(sub[1] - tau))
    return float(tau), float(np.degrees((phi0 + np.pi) % (2 * np.pi) - np.pi)), worst, f, S


def response(x, r, coefs, fs=FS, b=B, sb=EQ_SUBBAND):
    """Measured response X / R compared with the FIR coefs (Q1.17): max deviations in dB and in degrees over
    |f| <= B / 2. H is estimated per sub-band of sb Hz, sum X R* / sum |R|^2 (mean of the bins weighted by
    the energy of the reference): an 8-coefficient FIR does not vary over less than fs / 8, and the
    bin-by-bin ratio of two noisy spectra only measures the noise at the band edges."""
    n = 1 << int(math.ceil(math.log2(len(x))) + 1)
    X, R = np.fft.fft(x, n), np.fft.fft(r, n)
    f = np.fft.fftfreq(n, 1 / fs)
    c = np.array([complex(a, q) for a, q in coefs]) / 131072
    freqs, H, Hm = [], [], []
    for f0 in np.arange(-b / 2, b / 2, sb):
        m = (f >= f0) & (f < f0 + sb)
        w = np.abs(R[m]) ** 2
        fc = np.sum(f[m] * w) / np.sum(w)
        freqs.append(fc)
        H.append(np.sum(X[m] * np.conj(R[m])) / np.sum(w))
        Hm.append(np.sum(c * np.exp(-2j * np.pi * fc / fs * np.arange(len(c)))))
    freqs, H, Hm = np.array(freqs), np.array(H), np.array(Hm)
    e_db = 20 * np.log10(np.abs(H)) - 20 * np.log10(np.abs(Hm))
    e_deg = np.degrees(np.angle(H / Hm))
    return float(np.max(np.abs(e_db))), float(np.max(np.abs(e_deg))), freqs, H, Hm


def check(d):
    measures, eq = [], None
    for l in (d / "wte_scenario.txt").read_text().splitlines():
        m = l.split()
        if m and m[0] == "measure":
            measures.append([int(x) for x in m[1:]])
        elif m and m[0] == "eqtest":
            v = [int(x) for x in m[1:]]
            eq = (v[0], [(v[1], v[2]), (v[3], v[4])])
    lines = np.loadtxt(d / "wte_delays.txt", dtype=np.int64)
    if not measures or lines.size == 0:
        print("wte_delay_check: no measures", file=sys.stderr)
        return 2
    dates = lines[:, 0]
    channels = [lines[:, 1] + 1j * lines[:, 2], lines[:, 3] + 1j * lines[:, 4]]

    def segment(t, v):
        i = int(np.searchsorted(dates, t))
        assert dates[i] == t, "missing date"
        return channels[v][i - 60:i + 964]

    ok = True
    nominal = {0: 0.0, 16: 0.25, 32: 0.5, 64: 1.0, 237: 3.7, 6400: 100.0, 48: 0.75}
    t_ref = measures[0][1]
    print(" k   set t_frac  chan  programmed  nominal  measured  error (% Ts)  sub-bands (% Ts)  phi0 (deg)")
    for k, t, cset, tf, r1, r2 in measures:
        for v, r in ((0, r1), (1, r2)):
            tau, phi0, worst, _, _ = slope(segment(t, v), segment(t_ref, v))
            nom = nominal.get(r, r / 64)
            err = tau - nom
            good = abs(err) < TS_LIMIT and worst < TS_LIMIT
            ok &= good
            print(f"{k:2d}  {cset:4d} {tf:6d}   TX{v + 1}  {r / 64:10.5f} {nom:8.3f} {tau:9.5f}  {100 * err:+11.3f}"
                  f"  {100 * worst:16.3f}  {phi0:+10.3f}  {'' if good else 'X'}")
    if eq is not None:
        t, coefs = eq
        e_db, e_deg, *_ = response(segment(t, 1), segment(t_ref, 1), coefs)
        good = e_db < EQ_DB_LIMIT and e_deg < EQ_DEG_LIMIT
        ok &= good
        print(f"test equalizer (TX2): deviation from the model {e_db:.4f} dB, {e_deg:.4f} deg over "
              f"|f| <= {B / 2e6:.0f} MHz {'' if good else 'X'}")
        x, r = segment(t, 0), segment(t_ref, 0)
        same = np.array_equal(x, r)
        ok &= same
        print(f"TX1 (identity equalizer) bit-identical to the reference: {'yes' if same else 'NO'}")
    q = all(int(np.floor((x * 131071 + 65536) / 131072)) == x for x in range(-32768, 32768))
    print(f"equalizer identity (c0 = 131 071) exact for the 65 536 values: {'yes' if q else 'NO'}")
    ok &= q
    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


def main():
    if len(sys.argv) != 2:
        print(__doc__)
        return 2
    return check(Path(sys.argv[1]))


if __name__ == "__main__":
    sys.exit(main())
