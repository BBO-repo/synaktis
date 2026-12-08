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
  snr      phase RX2 - RX1 estimated on a pilot burst, then SNR against the level: one channel before and after the
           matched filter, plain sum and coherent sum of RX1 and RX2 (gain of the filter and of the coherent sum)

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
    null_fit = 10 * np.log10(max(a0 - np.hypot(bc, bs), 1e-9 * ref) / (a0 + np.hypot(bc, bs)))
    fig, ax = plt.subplots(figsize=(8, 4.5))
    ax.plot(ph, 10 * np.log10(p / ref), "o", ms=7, label="measured (one RX window per beam set)")
    ax.plot(fine, 10 * np.log10(np.maximum(fit, 1e-9) / ref), "k--", lw=0.8, label="two-channel model")
    ax.set(xlabel="phase of RX2 in the beam set (deg)", ylabel="beam power (dB)", ylim=(-50, 3),
           title=f"RX beam: maximum at {-theta:+.0f} deg, null {null_fit:.0f} dB (model)")
    ax.legend()
    print(f"beam: maximum at {-theta:+.1f} deg, null of the model {null_fit:.1f} dB at {(360 - theta) % 360 - 180:+.1f} deg "
          f"(lowest measured point {10 * np.log10(p.min() / ref):.1f} dB, beam sets every 30 deg)")
    finish(fig, folder, "beam", "RX beamforming in rx_bf: beam (M1) of RX1 and RX2, RX2 turned by the beam sets")


def plot_snr(folder, plan, h, d):
    """Pilot burst (first, full level): phase RX2 - RX1 at the peak of the matched filter. Then for each level: SNR of
    one channel before and after the matched filter, of the plain sum RX1 + RX2 and of the coherent sum (RX2 turned
    back by the phase of the pilot), all after the matched filter. SNR after the filter: peak power over the power
    of the filtered noise; before: power of the pulse over the power of the noise, per sample."""
    x1, x2 = rx(d[0], 1), rx(d[0], 2)
    pw, step = plan["tables"]["pw"][0], plan["tables"]["pri"][0]
    bursts = plan["burst"]
    lv = np.array([20 * np.log10(b["amp"] / bursts[0]["amp"]) for b in bursts])
    ref = chirp_ref(10e6, pw)
    mf = lambda s: np.convolve(s, np.conj(ref[::-1]), mode="full")[:len(s)]
    y1, y2 = mf(x1), mf(x2)
    e = np.abs(y1) ** 2 + np.abs(y2) ** 2
    k0 = int(np.argmax(e[:step + 2 * pw]))                  # peak of the pilot (end of the pulse in the window)
    peaks = k0 + step * np.arange(len(bursts))
    h1, h2 = y1[k0], y2[k0]
    phi = np.angle(h2 * np.conj(h1))
    ys = y1 + np.exp(-1j * phi) * y2                        # coherent sum, phase of the pilot compensated
    yr = y1 + y2                                            # plain sum, without compensation
    n = len(x1)
    # noise: filtered outputs away from every peak, raw samples outside every pulse (margins of 8 samples)
    out_mask = np.ones(n, bool)
    in_mask = np.ones(n, bool)
    out_mask[:pw + 8] = False
    for p in peaks:
        out_mask[max(p - pw - 8, 0):p + pw + 8] = False
        in_mask[max(p - pw - 8, 0):p + 9] = False
    noise_out = {k: np.mean(np.abs(y[out_mask]) ** 2) for k, y in (("1", y1), ("2", y2), ("s", ys), ("r", yr))}
    noise_in = {"1": np.mean(np.abs(x1[in_mask]) ** 2), "2": np.mean(np.abs(x2[in_mask]) ** 2)}

    def snr_in(x, ch, ks):
        p = np.mean([np.mean(np.abs(x[peaks[k] - pw + 1 + 4:peaks[k] + 1 - 4]) ** 2) for k in ks])
        return 10 * np.log10(max(p / noise_in[ch] - 1, 1e-6))

    def snr_out(y, key, ks):
        p = np.mean(np.abs(y[peaks[ks]]) ** 2)
        return 10 * np.log10(max(p / noise_out[key] - 1, 1e-6))

    levels = sorted(set(lv[1:]), reverse=True)
    rows = []
    for L in levels:
        ks = np.flatnonzero(lv == L)
        rows.append([L, snr_in(x1, "1", ks), snr_in(x2, "2", ks), snr_out(y1, "1", ks), snr_out(y2, "2", ks),
                     snr_out(yr, "r", ks), snr_out(ys, "s", ks)])
    rows = np.array(rows)
    pilot_in = [snr_in(x1, "1", [0]), snr_in(x2, "2", [0])]
    g_mf = 10 * np.log10(pw)
    # expected gains from the pilot: coherent sum (|h1| + |h2|)^2 / (n1 + n2), plain sum |h1 + h2|^2 / (n1 + n2),
    # against the better channel |h|^2 / n
    best = max(abs(h1) ** 2 / noise_out["1"], abs(h2) ** 2 / noise_out["2"])
    g_coh = 10 * np.log10((abs(h1) + abs(h2)) ** 2 / (noise_out["1"] + noise_out["2"]) / best)
    g_raw = 10 * np.log10(abs(h1 + h2) ** 2 / (noise_out["1"] + noise_out["2"]) / best)
    # measured gains on the levels where the filtered SNR is between 10 and 50 dB (well above the noise, below the
    # limit of the pilot)
    ok = (rows[:, 3] > 10) & (rows[:, 3] < 50) & (rows[:, 1] > -20)
    one = np.maximum(rows[:, 3], rows[:, 4])
    m_mf = np.median(rows[ok, 3] - rows[ok, 1]) if ok.any() else np.nan
    m_coh = np.median(rows[ok, 6] - one[ok]) if ok.any() else np.nan
    m_raw = np.median(rows[ok, 5] - one[ok]) if ok.any() else np.nan

    fig, ax = plt.subplots(1, 3, figsize=(17, 4.8))
    t = np.arange(n) / FS * 1e3
    smooth = np.convolve(np.abs(x1) ** 2, np.ones(16) / 16, mode="same") / noise_in["1"]   # 1 µs average
    ax[0].plot(t, 10 * np.log10(smooth), lw=0.6)
    for k in [0] + [int(np.flatnonzero(lv == L)[0]) for L in levels]:
        ax[0].annotate("pilot" if k == 0 else f"{lv[k]:.0f} dB", (t[peaks[k] - pw // 2],
                       10 * np.log10(smooth[peaks[k] - pw + 1:peaks[k]].max()) + 1.5), fontsize=8, ha="center")
    ax[0].set(xlabel="time (ms)", ylabel="power of RX1 over the noise (dB, 1 µs average)",
              title="RX1 before filtering: pilot, then 4 bursts per level", ylim=(-5, None))
    # weak level shown: the lowest one where the coherent sum is still 12 dB above the noise
    weak = [i for i, r in enumerate(rows) if r[6] > 12]
    i_w = weak[-1] if weak else len(rows) - 1
    k_w = int(np.flatnonzero(lv == rows[i_w, 0])[0])
    z = slice(peaks[k_w] - pw, peaks[k_w] + pw // 2)
    tz = (np.arange(n)[z] - peaks[k_w]) / FS * 1e6
    ax[1].plot(tz, np.abs(x1[z]) / noise_in["1"] ** 0.5, lw=0.5, color="0.6", label="RX1, before filtering")
    for y, key, lab in ((y1, "1", "RX1, matched filter"), (yr, "r", "RX1 + RX2, not compensated"),
                        (ys, "s", "RX1 + RX2, compensated (coherent)")):
        ax[1].plot(tz, np.abs(y[z]) / noise_out[key] ** 0.5, lw=0.9, label=lab)
    ax[1].set(xlabel="time from the peak (µs)", ylabel="amplitude over the rms noise",
              title=f"burst at {rows[i_w, 0]:.0f} dB: SNR {rows[i_w, 1]:.0f} dB (RX1) -> {rows[i_w, 6]:.0f} dB (coherent)")
    ax[1].legend(fontsize=8, loc="upper left")
    rows_p = np.where(rows > -40, rows, np.nan)            # SNR not measurable (no signal above the noise)
    rows_p[:, 1:3] = np.where(rows[:, 1:3] > -12, rows[:, 1:3], np.nan)   # below, lost in the error on the noise
    L = rows[:, 0]
    ax[2].plot(L, rows_p[:, 1], "o", color="0.5", label="RX1 before filtering")
    ax[2].plot(L, rows_p[:, 3], "s", label="RX1, matched filter")
    ax[2].plot(L, rows_p[:, 4], "s", mfc="none", label="RX2, matched filter")
    ax[2].plot(L, rows_p[:, 5], "^", label="RX1 + RX2, not compensated")
    ax[2].plot(L, rows_p[:, 6], "D", label="RX1 + RX2, coherent")
    base_in = pilot_in[0] + L
    ax[2].plot(L, base_in, "--", color="0.5", lw=0.8, label="pilot - level (RX1)")
    ax[2].plot(L, base_in + g_mf, "k--", lw=0.8, label=f"+ 10 log N = +{g_mf:.1f} dB")
    ax[2].set(xlabel="level of the burst (dB from the pilot)", ylabel="SNR (dB)",
              title=f"matched filter +{m_mf:.1f} dB, coherent sum +{m_coh:.1f} dB")
    ax[2].grid(alpha=0.3)
    ax[2].legend(fontsize=7)
    print(f"snr: phase RX2 - RX1 of the pilot {np.degrees(phi):+.1f} deg, pilot SNR {pilot_in[0]:.1f} / "
          f"{pilot_in[1]:.1f} dB (RX1 / RX2, before filtering)")
    for r in rows:
        print(f"  {r[0]:+4.0f} dB: before {r[1]:6.1f} / {r[2]:6.1f}, matched filter {r[3]:6.1f} / {r[4]:6.1f}, "
              f"sum {r[5]:6.1f}, coherent {r[6]:6.1f} dB")
    print(f"snr: gain of the matched filter {m_mf:+.1f} dB (10 log N = {g_mf:.1f} dB, N = {pw}), coherent sum "
          f"{m_coh:+.1f} dB (expected {g_coh:+.1f}), plain sum {m_raw:+.1f} dB (expected {g_raw:+.1f}), against the "
          f"better channel")
    finish(fig, folder, "snr", "SNR gain: matched filter, then coherent sum of RX1 and RX2 (phase estimated on a pilot)")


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
