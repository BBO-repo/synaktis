#!/usr/bin/env python3
"""Plots of a demonstration captured by pc/demo/capture.py: FOLDER/capture.npz -> FOLDER/<demo>.png.

Usage: plots.py FOLDER [FOLDER...]

  tone     I/Q of RX2 around the start of the pulse, envelope of the window, spectrum of the pulse (peak at +1 MHz)
  chirp    spectrogram of RX2 (frequency ramp), pulse compression by the matched filter (resolution about 15 m)
  pulses   envelope of RX2 over the burst, with the measured PRI and PW of each pulse
  barker   RX2 brought back to its phase (chips of +/-1), matched filter of the Barker 13 code (side lobes at 1/13)
  phase    phase of RX2 against RX1 measured in each window, against the phase set by the channel set
  delay    delay of RX2 against RX1 measured in each window (cross-spectrum), against the delay of the channel set
  beam     power of the RX beam (M1) in each window, against the phase of RX2 in its beam set (beam pattern)

Each plot also prints its figures of merit. Dependencies: numpy, matplotlib (Agg: no display needed); tomllib or tomli.
"""
import json
import sys
from pathlib import Path

import numpy as np

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

try:
    import tomllib
except ImportError:
    import tomli as tomllib

FS = 15_625_000
C = 299_792_458.0


def load(folder):
    z = np.load(folder / "capture.npz")
    headers = json.loads(str(z["headers"]))
    data = [z[f"w{k:03d}"].astype(float) for k in range(len(headers))]
    plan = tomllib.loads((folder / "plan.toml").read_text(encoding="utf-8"))
    return plan, headers, data


def rx(x, ch):
    """Complex samples of RX1 (ch 1) or RX2 (ch 2) of an M2 window, of the beam (ch 0) of an M1 window."""
    if ch == 0:
        return x[:, 0] + 1j * x[:, 1]
    return x[:, 2 * ch - 2] + 1j * x[:, 2 * ch - 1]


def pulse_region(s, rel=0.3):
    """Indexes where the envelope is above rel × its maximum (the pulse), with the edges trimmed."""
    e = np.abs(s)
    k = np.flatnonzero(e > rel * e.max())
    a, b = k[0], k[-1]
    m = max(2, (b - a) // 20)
    return slice(a + m, b - m)


def db(x):
    return 20 * np.log10(np.maximum(np.abs(x), 1e-12))


def finish(fig, folder, name, title):
    fig.suptitle(title, fontsize=11)
    fig.tight_layout()
    out = folder / f"{name}.png"
    fig.savefig(out, dpi=120)
    plt.close(fig)
    print(out)


def chirp_ref(b, n):
    t = np.arange(n)
    return np.exp(2j * np.pi * (-b / 2 * t / FS + b / (2 * n) * t * t / FS))


def plot_tone(folder, plan, h, d):
    s = rx(d[0], 2)
    t = np.arange(len(s)) / FS * 1e6
    reg = pulse_region(s)
    seg = s[reg] * np.hanning(reg.stop - reg.start)
    spec = np.fft.fftshift(np.fft.fft(seg, 1 << 16))
    f = np.fft.fftshift(np.fft.fftfreq(1 << 16, 1 / FS)) / 1e6
    f_peak = f[np.argmax(np.abs(spec))]
    fig, ax = plt.subplots(1, 3, figsize=(15, 4))
    ax[0].plot(t, np.abs(s), lw=0.8)
    ax[0].set(xlabel="time (µs)", ylabel="|RX2| (counts)", title="envelope of the window")
    z = slice(max(reg.start - 60, 0), reg.start + 100)
    ax[1].plot(t[z], s.real[z], label="I")
    ax[1].plot(t[z], s.imag[z], label="Q")
    ax[1].set(xlabel="time (µs)", ylabel="counts", title="start of the pulse: I and Q")
    ax[1].legend()
    ax[2].plot(f, db(spec) - db(spec).max(), lw=0.8)
    ax[2].set(xlabel="frequency from the LO (MHz)", ylabel="dB", title=f"spectrum of the pulse: peak at {f_peak:+.3f} MHz",
              xlim=(-FS / 2e6, FS / 2e6), ylim=(-90, 3))
    print(f"tone: peak at {f_peak:+.4f} MHz (set +1 MHz), pulse {len(s[reg]) / FS * 1e6:.1f} µs")
    finish(fig, folder, "tone", "CW pulse at +1 MHz on TX2, received on RX2")


def plot_chirp(folder, plan, h, d):
    s = rx(d[0], 2)
    pw = plan["tables"]["pw"][0]
    n_fft, hop = 64, 4
    frames = [s[k:k + n_fft] * np.hanning(n_fft) for k in range(0, len(s) - n_fft, hop)]
    sg = np.abs(np.fft.fftshift(np.fft.fft(frames, axis=1), axes=1)).T
    ref = chirp_ref(10e6, pw)
    mf = np.convolve(s, np.conj(ref[::-1]), mode="full")
    k0 = np.argmax(np.abs(mf))
    m = np.abs(mf) / np.abs(mf).max()
    r = (np.arange(len(mf)) - k0) / FS * C / 2
    # -3 dB width of the compressed pulse, measured on the peak interpolated 16 times (zeros added in the middle of
    # the spectrum, at the highest frequencies)
    seg = np.fft.fftshift(np.fft.fft(mf[k0 - 32:k0 + 32]))
    up = np.abs(np.fft.ifft(np.fft.ifftshift(np.pad(seg, (32 * 15, 32 * 15)))))
    up /= up.max()
    width = np.count_nonzero(up > 0.5 ** 0.5) / 16 / FS
    fig, ax = plt.subplots(1, 2, figsize=(13, 4.5))
    ax[0].imshow(20 * np.log10(sg / sg.max() + 1e-6), aspect="auto", origin="lower", vmin=-40, cmap="viridis",
                 extent=(0, len(s) / FS * 1e6, -FS / 2e6, FS / 2e6))
    ax[0].set(xlabel="time (µs)", ylabel="frequency from the LO (MHz)", title="spectrogram of RX2: ramp from -5 to +5 MHz")
    # compressed pulse interpolated 8 times for the plot (zeros added in the middle of the spectrum)
    spec = np.fft.fftshift(np.fft.fft(mf))
    n8 = 8 * len(mf)
    fine = np.abs(np.fft.ifft(np.fft.ifftshift(np.pad(spec, ((n8 - len(mf)) // 2, n8 - len(mf) - (n8 - len(mf)) // 2)))))
    k8 = np.argmax(fine)
    r8 = (np.arange(len(fine)) - k8) / (8 * FS) * C / 2
    ax[1].plot(r8, db(fine / fine.max()), lw=0.8)
    ax[1].set(xlabel="range (m)", ylabel="dB", xlim=(-150, 150), ylim=(-50, 3),
              title=f"pulse compression: -3 dB width {width * 1e9:.0f} ns = {width * C / 2:.1f} m")
    print(f"chirp: compressed pulse -3 dB width {width * 1e9:.0f} ns ({width * C / 2:.1f} m), from a pulse of "
          f"{pw / FS * 1e6:.1f} µs: compression ratio {pw / FS / width:.0f}")
    finish(fig, folder, "chirp", "Linear chirp of 10 MHz in 20 µs on TX2, received on RX2")


def plot_pulses(folder, plan, h, d):
    s = rx(d[0], 2)
    e = np.abs(s)
    on = e > 0.5 * e.max()
    starts = np.flatnonzero(np.diff(on.astype(int)) == 1) + 1
    stops = np.flatnonzero(np.diff(on.astype(int)) == -1) + 1
    starts, stops = starts[:len(stops)], stops[:len(starts)]
    pw = (stops - starts) / FS * 1e6
    pri = np.diff(starts) / FS * 1e6
    t = np.arange(len(s)) / FS * 1e3
    fig, ax = plt.subplots(figsize=(13, 4.5))
    ax.plot(t, e, lw=0.6)
    for k, (a, b) in enumerate(zip(starts, stops)):
        ax.annotate(f"PW {pw[k]:.1f}", (a / FS * 1e3, e.max() * 1.03), fontsize=8)
        if k < len(pri):
            ax.annotate(f"PRI {pri[k]:.0f} µs", ((a + starts[k + 1]) / 2 / FS * 1e3, e.max() * 0.5), fontsize=8,
                        ha="center")
    ax.set(xlabel="time (ms)", ylabel="|RX2| (counts)", ylim=(0, e.max() * 1.12))
    print(f"pulses: {len(starts)} pulses, PW (µs) {np.round(pw, 1).tolist()}, PRI (µs) {np.round(pri, 1).tolist()}")
    finish(fig, folder, "pulses", "Burst of 8 CW pulses with staggered PRI (100/130/100/170 µs) and PW (10/5/20/15 µs)")


def plot_barker(folder, plan, h, d):
    s = rx(d[0], 2)
    chips = np.array([1, 1, 1, 1, 1, -1, -1, 1, 1, -1, 1, -1, 1])
    ref = np.repeat(chips, 4).astype(float)
    mf = np.convolve(s, ref[::-1], mode="full")
    k0 = np.argmax(np.abs(mf))
    ph = np.angle(mf[k0])
    s0 = s * np.exp(-1j * ph)                       # brought back to the phase of the code
    start = k0 - len(ref) + 1
    m = np.abs(mf) / np.abs(mf[k0])
    side = np.max(np.r_[m[:k0 - 3], m[k0 + 4:]])
    lag = (np.arange(len(mf)) - k0) / 4
    fig, ax = plt.subplots(1, 2, figsize=(13, 4.5))
    z = slice(max(start - 16, 0), start + len(ref) + 16)
    tt = (np.arange(len(s))[z] - start) / 4
    ax[0].plot(tt, s0.real[z] / np.abs(s0[start:start + len(ref)]).mean(), label="I (in phase)")
    ax[0].step(np.arange(13), chips, where="post", color="k", lw=0.8, label="code")
    ax[0].set(xlabel="chip", ylabel="normalized", title="RX2 brought back to the phase of the code")
    ax[0].legend()
    ax[1].plot(lag, db(m), lw=0.9)
    ax[1].axhline(db(1 / 13), color="r", ls="--", lw=0.8, label="1/13 (-22.3 dB)")
    ax[1].set(xlabel="delay (chips)", ylabel="dB", xlim=(-20, 20), ylim=(-40, 3),
              title=f"matched filter: highest side lobe {db(side):.1f} dB")
    ax[1].legend()
    print(f"barker: highest side lobe {db(side):.1f} dB (ideal -22.3 dB)")
    finish(fig, folder, "barker", "Barker 13 code (4 samples per chip) from the waveform table, TX2 -> RX2")


def plot_phase(folder, plan, h, d):
    set_ph = np.array([c["phase2_deg"] for c in plan["cset"]])
    meas = []
    for x in d:
        r1, r2 = rx(x, 1), rx(x, 2)
        reg = pulse_region(r2)
        meas.append(np.degrees(np.angle(np.sum(r2[reg] * np.conj(r1[reg])))))
    meas = np.array(meas)
    rel = (meas - meas[0] + 180) % 360 - 180
    rel = np.where(rel < -1, rel + 360, rel)
    err = (rel - set_ph + 180) % 360 - 180
    fig, ax = plt.subplots(1, 2, figsize=(12, 4.5))
    ax[0].plot(set_ph, rel, "o", ms=8, label="measured")
    ax[0].plot([0, 360], [0, 360], "k--", lw=0.8, label="set")
    ax[0].set(xlabel="phase of TX2 in the channel set (deg)", ylabel="phase RX2 - RX1, from the first (deg)",
              title="phase set by the channel set")
    ax[0].legend()
    ax[1].bar([f"{p:.0f}°" for p in set_ph], err)
    ax[1].set(ylabel="error (deg)", title=f"error: max {np.abs(err).max():.2f} deg")
    print(f"phase: set {set_ph.tolist()}, measured {np.round(rel, 2).tolist()}, error max {np.abs(err).max():.2f} deg")
    finish(fig, folder, "phase", "Phase of TX2 turned by the channel sets of the WTE (CW on TX1 and TX2)")


def delay_between(r1, r2, band=4e6):
    """Delay of r2 against r1 (samples) from the slope of the phase of the cross-spectrum over +/- band."""
    n = 1 << 14
    x = np.fft.fft(r2, n) * np.conj(np.fft.fft(r1, n))
    f = np.fft.fftfreq(n, 1 / FS)
    k = np.abs(f) < band
    ph = np.unwrap(np.angle(x[k][np.argsort(f[k])]))
    slope = np.polyfit(np.sort(f[k]), ph, 1, w=np.abs(x[k][np.argsort(f[k])]))[0]
    return -slope / (2 * np.pi) * FS


def plot_delay(folder, plan, h, d):
    set_d = np.array([c["delay2"] for c in plan["cset"]])
    meas = np.array([delay_between(rx(x, 1), rx(x, 2)) for x in d])
    rel = meas - meas[0]
    err = rel - set_d
    fig, ax = plt.subplots(1, 2, figsize=(12, 4.5))
    ax[0].plot(set_d, rel, "o", ms=8, label="measured")
    ax[0].plot([0, set_d.max()], [0, set_d.max()], "k--", lw=0.8, label="set")
    ax[0].set(xlabel="delay of TX2 in the channel set (samples)", ylabel="delay RX2 - RX1, from the first (samples)",
              title="true time delay (1 sample = 64 ns)")
    ax[0].legend()
    ax[1].bar([f"{x:g}" for x in set_d], err * 64)
    ax[1].set(xlabel="set delay (samples)", ylabel="error (1/64 sample)", title=f"error: max {np.abs(err).max() * 64:.2f}/64 sample")
    print(f"delay: set {set_d.tolist()}, measured {np.round(rel, 3).tolist()}, error max {np.abs(err).max() * 64:.2f}/64 sample")
    finish(fig, folder, "delay", "True time delay of TX2 by the channel sets of the WTE (chirp of 10 MHz)")


def plot_beam(folder, plan, h, d):
    ph = np.array([b["phase2_deg"] for b in plan["bset"]])
    p = np.array([np.mean(np.abs(rx(x, 0)[16:]) ** 2) for x in d])
    order = np.argsort(ph)
    ph, p = ph[order], p[order]
    # fit of |a + b exp(j (phi + theta))|^2 = A + B cos(phi + theta)
    m = np.c_[np.ones_like(ph), np.cos(np.radians(ph)), -np.sin(np.radians(ph))]
    a0, bc, bs = np.linalg.lstsq(m, p, rcond=None)[0]
    theta = np.degrees(np.arctan2(bs, bc))
    fine = np.linspace(-180, 180, 361)
    fit = a0 + np.hypot(bc, bs) * np.cos(np.radians(fine + theta))
    ref = p.max()
    fig, ax = plt.subplots(figsize=(8, 4.5))
    ax.plot(ph, 10 * np.log10(p / ref), "o", ms=7, label="measured (one RX window per beam set)")
    ax.plot(fine, 10 * np.log10(np.maximum(fit, 1e-9) / ref), "k--", lw=0.8, label="two-channel model")
    ax.set(xlabel="phase of RX2 in the beam set (deg)", ylabel="beam power (dB)", ylim=(-50, 3),
           title=f"RX beam: maximum at {-theta:+.0f} deg, null depth {10 * np.log10(p.min() / ref):.1f} dB")
    ax.legend()
    print(f"beam: maximum at {-theta:+.1f} deg, depth of the null {10 * np.log10(p.min() / ref):.1f} dB")
    finish(fig, folder, "beam", "RX beamforming in rx_bf: beam (M1) of RX1 and RX2, RX2 turned by the beam sets")


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    code = 0
    for f in sys.argv[1:]:
        folder = Path(f)
        plan, headers, data = load(folder)
        name = plan["plan"]["name"]
        fn = globals().get(f"plot_{name}")
        if fn is None or not data:
            print(f"{folder}: no plot for {name} or no window", file=sys.stderr)
            code = 1
            continue
        fn(folder, plan, headers, data)
    return code


if __name__ == "__main__":
    sys.exit(main())
