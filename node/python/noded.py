#!/usr/bin/env python3
"""noded: node service.

Usage: noded.py [--config F.toml]

One process, five threads:
  commands      ZeroMQ REP (command_port): heartbeat, status, configure, waveform, plan, cancel, calibrate,
                read_pl_log, clear, arm_hpa, stream, stream_stop, identity, update (package in a second frame),
                refclk, coefs, role
  monitor       every 100 ms: safety and l_clk (AXI domain), COUNTER, PPS, heartbeat; relay of the PL log and of the
                evt_in edges (numbered entries, ring buffer, topic pl_log); telemetry at 1 Hz (topic telemetry);
                state machine
  init          BOOT -> REF_LOCK -> TIME_SYNC -> RF_INIT -> CAL, at start-up and when leaving SAFE
  plan          pushes the bursts (and the RX windows) of an accepted plan, end of the plan
  capture       plan with RX windows: reads the ADI DMA, cuts the windows by their headers and publishes them on
                rx_port (PUB, topic rx: JSON header, then int16 samples)

Dated coefficients (command coefs): during a plan, the channel sets of the WTE and the beam sets of rx_bf named by
the plan (logical sets) are mapped to physical sets repetition by repetition; new coefficients are written into a
free physical set (referenced by no repetition still to run), then every repetition from N on references it. N must
be a repetition not pushed yet: the change is dated by the descriptor, never in the middle of a burst or of a
window. Outside a plan, coefs writes the sets directly, and the per-channel RX correction (CAL_W, CAL_D of rx_bf,
which acts at once).

State machine: REF_LOCK = profile (fs, ENSM in pin-controlled FDD, radio settings) and AD9361 PLLs locked;
TIME_SYNC = PPS present, period within ± ppm_max, TAI second of the timebase consistent with the system time
(chrony); RF_INIT = safety, WTE, rx_bf, start-up causes cleared; CAL = RX coefficients of the [cal] file loaded
into rx_bf. Outside READY, ARMED and RUNNING, the manual forcing of safety is on (RF outputs at the safe level, WTE
cut).

Faults (to SAFE, in any ready state): no heartbeat for heartbeat_timeout_s, loss of l_clk (LCLK_STATUS), frozen
COUNTER, interlock or emergency stop, PPS lost during a plan. PPS lost outside a plan: DEGRADED (plans refused),
back by itself. Leaving SAFE once every cause is gone: heartbeat and PPS back, l_clk present (full reinitialization
of the radio, then LCLK_CLEAR), interlock and emergency stop cleared by the command clear (never by themselves),
calibration reloaded.

The blocks of the l_clk domain (timebase, wte, rx_bf) are only read after checking in safety (AXI domain) that
l_clk is present: without it, the bridge answers SLVERR, which the kernel may turn into SIGBUS.

Deployment (node_update.py): identity (DNA and BUILD_HASH read in the timebase without l_clk, image, boot set and
DTB variant) announced over mDNS (type _rfnode._tcp, TXT dna, slot, image, bit, sw, proto, refclk) and in the
telemetry. At start-up, a rollback done by U-Boot is seen and recorded. While an update is tried, the first full
initialization (up to CAL, without failure) confirms the boot set; without confirmation confirm_delay_s after the
kernel start, reboot (U-Boot counts the failed trial). update and refclk put the node in SAFE (cause UPDATE), then
reboot it.

Standard library, python3-zmq, numpy and libiio (radio, stream). The node modules are imported from the same folder
(/opt/node).
"""
import argparse
import base64
import collections
import json
import math
import os
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import tomllib
import uuid
from pathlib import Path

import numpy as np
import zmq

import ad9361_txrx_enable
import identity
import node_update
import rx_bf
import sys_timebase
import tx_wte
from sys_safety import (ARM1, ARM2, AXI_FREQ, HPA_ARM, HPA_KICK, HPA_MASK, HPA_TIMEOUT, IN_FILTER, LCLK_CLEAR,
                        LCLK_STATUS, RF_OUT_FORCE, SAFE_LEVEL, SAFETY_CLEAR, SAFETY_CTRL, SAFETY_STATUS, Safety)
from sys_timebase import (COUNTER, EXPECTED_FS, LOG_INJECT, LOG_LOST, OVF_COUNT, PERIOD_TOL, PPS_LATCH,
                          PPS_PERIOD, STATUS as TB_STATUS, TAI, TAI_UTC, Timebase)

VERSION = "1.0"
PROTO = 1
LOG_BATCH = 500                      # PL log entries read per cycle (the PL queue holds 768)
OVF_GAP_S = 0.1                      # overflows less than 0.1 s apart: a single episode
STATES = ("BOOT", "REF_LOCK", "TIME_SYNC", "RF_INIT", "CAL", "READY", "ARMED", "RUNNING", "DEGRADED", "SAFE")
INIT = ("BOOT", "REF_LOCK", "TIME_SYNC", "RF_INIT", "CAL")
READY_STATES = ("READY", "ARMED", "RUNNING")
CAUSES = ("HEARTBEAT", "PPS", "LCLK", "COUNTER", "ILK", "ESTOP", "CAL", "INIT", "UPDATE")
# LOG_INJECT (source 15): codes of noded
INJ_STATE, INJ_PLAN, INJ_PLAN_END, INJ_SAFE, INJ_REFUSED = 0x20, 0x21, 0x22, 0xA0, 0xA1
INJ_UPDATE, INJ_UPDATE_FAILED = 0x23, 0xA2           # arguments below
UPD_INSTALLED, UPD_CONFIRMED, UPD_REFCLK = 1, 2, 3
FAILED_ROLLBACK, FAILED_DELAY = 1, 2
INJ_COEFS, INJ_ROLE = 0x24, 0x25           # repetition N (0xFFFF outside a plan); 0 radar, 1 cal
ROLES = ("radar", "cal")
REFUSALS = {"LATE": 1, "WTE_REFUSED": 2, "SAFETY": 3, "RX_REFUSED": 4}
PS_NAMES = {INJ_STATE: "STATE", INJ_PLAN: "PLAN", INJ_PLAN_END: "PLAN_END", INJ_SAFE: "SAFE",
            INJ_REFUSED: "PLAN_REFUSED", INJ_UPDATE: "UPDATE", INJ_UPDATE_FAILED: "UPDATE_FAILED",
            INJ_COEFS: "COEFS", INJ_ROLE: "ROLE"}
RX_QUEUE = 16                              # descriptors in the rx_bf queue
DMA_BLOCK = 4096                           # elements per block of the ADI DMA (libiio buffer)
PADDING = (400, DMA_BLOCK + 1024)          # padding window after the windows of a repetition: gap, duration; longer
                                           # than a block: the block that carries the end of the repetition ends at
                                           # once (otherwise it waits for the data of the next repetition)
MAX_BUFFERS = 64
RX_GAP = 350                               # rx_bf: minimum gap between two windows with different parameters
SOURCES = {0: "timebase", 1: "safety", 3: "wte", 4: "rx_bf", 15: "PS"}


class CmdError(Exception):
    """Command error: protocol code and message."""

    def __init__(self, code, message):
        super().__init__(message)
        self.code = code


# ---------------------------------------------------------------------------------------------------
# Schemas: any unknown key is an error, before any action on the radio

def integer(lo, hi):
    return lambda v: isinstance(v, int) and not isinstance(v, bool) and lo <= v <= hi


def number(lo, hi):
    return lambda v: isinstance(v, (int, float)) and not isinstance(v, bool) and lo <= v <= hi


def string(v):
    return isinstance(v, str) and len(v) <= 200


def list_of(check, n_min, n_max):
    return lambda v: isinstance(v, list) and n_min <= len(v) <= n_max and all(check(x) for x in v)


U32 = integer(0, 2**32 - 1)
B64 = lambda v: isinstance(v, str)
EQ_PAIR = list_of(integer(-131072, 131071), 2, 2)
# channel set of the WTE (delays 0 to 255 + 63/64) or beam set of rx_bf (same fields)
SCHEMA_SET = {"num": (integer(0, 15), True), "amp1": (number(0, 1), True), "phase1_deg": (number(-360, 360), True),
              "delay1": (number(0, 255 + 63 / 64), True), "amp2": (number(0, 1), True),
              "phase2_deg": (number(-360, 360), True), "delay2": (number(0, 255 + 63 / 64), True)}
SCHEMA_CAL_CHANNEL = {"amp": (number(0, 1), True), "phase_deg": (number(-360, 360), True),
                      "delay": (number(0, 15 + 63 / 64), True)}

# key -> (check or nested schema, required); a list of schemas: [schema, min, max]
SCHEMA_PLAN = {
    "plan": ({"name": (string, True), "description": (string, False), "fs_hz": (integer(1, 61_440_000), True),
              "margin_samples": (integer(0, 10**7), False), "rotation": (integer(0, 1), False)}, True),
    "pilot": ({"inc": (integer(-2**31, 2**32 - 1), True), "gain": (integer(-32768, 65535), True)}, False),
    "duty": ({"duty_max": (U32, True), "duty_rate": (integer(0, 65536), True)}, True),
    "watchdog": ({"wdg_max": (U32, True)}, True),
    "rf": ({"cfg": (list_of(lambda c: isinstance(c, list) and len(c) == 4 and integer(0, 7)(c[0])
                            and integer(0, 1)(c[1]) and integer(0, 255)(c[2]) and integer(0, 255)(c[3]), 8, 8), True),
            "direct": (integer(0, 255), True)}, True),
    "tables": ({"pri": (list_of(integer(2, 2**32 - 1), 1, 1024), True), "pw": (list_of(U32, 1, 1024), True),
                "waveforms_b64": (B64, False)}, True),
    "slot": ([{"num": (integer(0, 15), True), "words": (list_of(U32, 4, 4), True)}, 0, 16], True),
    "burst": ([{"dt": (integer(0, 2**40), True), "n": (U32, True), "pri": (list_of(integer(0, 1023), 2, 2), True),
                "pw": (list_of(integer(0, 1023), 2, 2), True), "slot": (integer(0, 15), True),
                "channels": (integer(1, 3), True), "pilot": (integer(0, 1), True), "chain": (integer(0, 1), True),
                "amp": (integer(0, 32767), True), "cset": (integer(0, 15), False), "t_frac": (integer(0, 63), False)},
               1, 64], True),
    "eq": ({"tx1": (list_of(EQ_PAIR, 8, 8), False), "tx2": (list_of(EQ_PAIR, 8, 8), False)}, False),
    "cset": ([SCHEMA_SET, 0, 16], False),
    # RX windows of each repetition (dt from the start of the repetition) and beam sets of rx_bf
    "window": ([{"dt": (integer(0, 2**40), True), "duration": (integer(4, 2**24), True),
                 "mode": (lambda v: v in ("M1", "M2"), True), "decim": (lambda v: v in (1, 2, 4), True),
                 "raw_cal": (integer(0, 1), False), "rx_mask": (integer(1, 3), False), "bset": (integer(0, 15), False)},
                0, RX_QUEUE - 1], False),
    "bset": ([SCHEMA_SET, 0, 16], False),
}
SCHEMA_CMD = {
    "heartbeat": {"t_tai": (number(0, 1e12), True), "epoch": (U32, True), "controller": (string, False)},
    "status": {},
    "configure": {"radio": ({"lo_rx_hz": (integer(70_000_000, 6_000_000_000), False),
                             "lo_tx_hz": (integer(70_000_000, 6_000_000_000), False),
                             "fs_hz": (integer(2_083_334, 61_440_000), False),
                             "rf_bandwidth_hz": (integer(200_000, 56_000_000), False)}, False),
                  "rx": ({"gain_db": (list_of(number(-3, 71), 2, 2), False)}, False),
                  "tx": ({"atten_db": (list_of(number(0, 89.75), 2, 2), False)}, False)},
    "waveform": {"address": (integer(0, 32767), True), "channel": (integer(1, 2), False), "iq_b64": (B64, True)},
    "plan": {"id": (string, True), "start_tai": (number(0, 1e12), True), "repeat": (integer(1, 10**6), False),
             "period_s": (number(0, 1e5), False), "horizon_s": (number(0.01, 10), False), "plan": (SCHEMA_PLAN, True)},
    "coefs": {"id": (string, False), "plan": (string, False), "from_rep": (integer(0, 10**6), False),
              "wte": ([SCHEMA_SET, 0, 16], False), "rx_bf": ([SCHEMA_SET, 0, 16], False),
              "cal_rx": ({"rx1": (SCHEMA_CAL_CHANNEL, False), "rx2": (SCHEMA_CAL_CHANNEL, False)}, False)},
    "role": {"role": (lambda v: v in ROLES, True)},
    "cancel": {},
    "calibrate": {},
    "read_pl_log": {"since": (integer(0, 2**63), True), "max": (integer(1, 20000), False)},
    "clear": {},
    "arm_hpa": {},
    "stream": {"segments": ([{"duration_s": (number(0.001, 1e5), True),
                              "mode": (lambda v: v in ("M1", "M2", "M3"), True),
                              "decim": (lambda v: v in (1, 2, 4), True), "raw_cal": (integer(0, 1), False),
                              "rx_mask": (integer(1, 3), False), "bset": (integer(0, 15), False),
                              "window_s": (number(0.001, 1e5), False), "period_s": (number(0.001, 1e5), False)},
                             1, 64], True),
               "duration_s": (number(1, 86400), True), "port": (integer(1, 65535), False), "pc": (string, True),
               "pattern": (integer(0, 1), False), "sid": (U32, False), "samples_per_packet": (integer(100, 8000), False),
               "stop_on_overflow": (integer(0, 1), False)},
    "stream_stop": {},
    "identity": {},
    "update": {"sha256": (lambda v: isinstance(v, str) and len(v) == 64 and all(c in "0123456789abcdef" for c in v),
                          True),
               "size": (integer(1, 2**28), True)},
    "refclk": {"variant": (lambda v: v in node_update.VARIANTS, True)},
}


def validate(d, schema, path=""):
    """Strict check: raises CmdError(UNKNOWN_KEY or SCHEMA) at the first mismatch."""
    if not isinstance(d, dict):
        raise CmdError("SCHEMA", f"{path or 'message'}: object expected")
    for k in d:
        if k not in schema:
            raise CmdError("UNKNOWN_KEY", f"unknown key: {path}{k}")
    for k, (check, required) in schema.items():
        if k not in d:
            if required:
                raise CmdError("SCHEMA", f"missing key: {path}{k}")
            continue
        v = d[k]
        if isinstance(check, dict):
            validate(v, check, f"{path}{k}.")
        elif isinstance(check, list):
            sub, n_min, n_max = check
            if not isinstance(v, list) or not n_min <= len(v) <= n_max:
                raise CmdError("SCHEMA", f"{path}{k}: list of {n_min} to {n_max} elements expected")
            for i, e in enumerate(v):
                validate(e, sub, f"{path}{k}[{i}].")
        elif not check(v):
            raise CmdError("SCHEMA", f"invalid value: {path}{k} = {v!r}")


def check_plan(p, fs, cfg):
    """Checks of the plan beyond the schema; returns the decoded waveforms (bytes) or None."""
    if p["plan"]["fs_hz"] != fs:
        raise CmdError("SCHEMA", f"plan.fs_hz = {p['plan']['fs_hz']}, fs of the node = {fs}")
    if p["duty"]["duty_rate"] > cfg["wte"]["duty_rate_max"] or p["duty"]["duty_max"] > cfg["wte"]["duty_max_max"]:
        raise CmdError("SCHEMA", "duty cycle beyond the limits of the node (noded.toml [wte])")
    slots = {s["num"]: s["words"] for s in p["slot"]}
    for s in p["slot"]:
        if s["words"][0] & 7 == 4:
            raise CmdError("SCHEMA", f"slot {s['num']}: DMA stream not supported by noded")
    for i, b in enumerate(p["burst"]):
        if b["slot"] not in slots:
            raise CmdError("SCHEMA", f"burst[{i}].slot {b['slot']} not defined")
        for t in ("pri", "pw"):
            start, n = b[t]
            if n < 1 or start + n > len(p["tables"][t]):
                raise CmdError("SCHEMA", f"burst[{i}].{t} outside the table")
    waveforms = None
    if "waveforms_b64" in p["tables"]:
        try:
            waveforms = base64.b64decode(p["tables"]["waveforms_b64"], validate=True)
        except ValueError:
            raise CmdError("SCHEMA", "tables.waveforms_b64: invalid base64") from None
        if len(waveforms) % 4 or len(waveforms) > 4 * 32768:
            raise CmdError("SCHEMA", "tables.waveforms_b64: int16 I, Q, at most 32 768 samples")
    return waveforms


def plan_duration(p):
    pri = p["tables"]["pri"]
    return max(b["dt"] + sum(pri[b["pri"][0] + k % b["pri"][1]] for k in range(min(b["n"], 10**6)))
               for b in p["burst"])


def window_params(f):
    """Input parameters of rx_bf for a window (two windows that differ must be far enough apart)."""
    return (f["mode"], f.get("raw_cal", 1), f.get("rx_mask", 3), f.get("bset", 0))


def plan_windows(p):
    """Windows of a repetition sorted by dt, followed by the padding window (M2, x1) that pushes the last elements out
    of util_ad9361_adc_fifo (transfers by 8) and of the DMA (blocks of DMA_BLOCK); rx_bf checks. Returns (windows,
    end of the last one, elements of the ADI DMA per repetition)."""
    wins = sorted(p.get("window", []), key=lambda f: f["dt"])
    if not wins:
        return [], 0, 0
    for i, f in enumerate(wins):
        if f["dt"] % f["decim"] or f["duration"] % f["decim"] or f["duration"] // f["decim"] < 4:
            raise CmdError("SCHEMA", f"window[{i}]: dt and duration multiples of the decimation, 4 samples at least")
        if i:
            g = wins[i - 1]
            gap = f["dt"] - (g["dt"] + g["duration"])
            minimum = RX_GAP if window_params(f) != window_params(g) else (4 if f["decim"] == 1 else 0)
            if gap < minimum:
                raise CmdError("SCHEMA", f"window[{i}]: {gap} samples after the previous one, {minimum} at least")
    end = max(f["dt"] + f["duration"] for f in wins)
    b = dict(dt=(end + PADDING[0] + 15) // 16 * 16, duration=PADDING[1], mode="M2", decim=1, raw_cal=1, rx_mask=3,
             bset=0, padding=True)
    wins.append(b)
    elements = sum(4 + f["duration"] // f["decim"] for f in wins)
    return wins, b["dt"] + b["duration"], elements


class Splitter:
    """Cuts the ADI DMA stream (elements of 4 int16) by the rx_bf headers themselves: element whose upper half
    (channel 1) is 0x5257 (outside the range of the 12-bit ADC), expected descriptor number and t_open. A window is
    returned when the next header is read; if its data do not have the expected length (overflow of the ADI FIFO,
    OVF), it is returned without data. A loss never shifts the next windows."""

    def __init__(self):
        self.expected = {}                       # descriptor number -> window
        self.rest = np.zeros((0, 4), dtype="<i2")
        self.truncated = 0

    def add(self, f):
        self.expected[f["id"]] = f

    def advance(self, block):
        """[(window, data n × 4 or None if truncated)] of the finished windows."""
        x = np.concatenate([self.rest, block.reshape(-1, 4)])
        u = x.astype(np.int64) & 0xFFFF
        heads = []
        for i in np.flatnonzero(u[:, 1] == rx_bf.MAGIC):
            if i + 4 > len(x):
                break
            f = self.expected.get(int(u[i, 0]))
            if f is None or (u[i + 2, 0] | u[i + 2, 1] << 16 | (u[i + 3, 0] | u[i + 3, 1] << 16) << 32) != f["t_open"]:
                continue
            f["seq"] = int(u[i + 1, 1])
            heads.append((int(i), f))
        outputs = []
        for (i, f), (j, _) in zip(heads, heads[1:]):
            del self.expected[f["id"]]
            d = x[i + 4:j]
            if len(d) != f["n"]:
                self.truncated += 1
                f["received"] = len(d)
                d = None
            outputs.append((f, d))
        self.rest = x[heads[-1][0]:] if heads else x[-3:]
        return outputs


class RxCapture:
    """ADI DMA (cf-ad9361-lpc, 4 channels) read through libiio, one block of DMA_BLOCK elements at a time, on
    `buffers` kernel buffers (libiio: 4 by default); replaced by the simulated board for the tests off the board."""

    def __init__(self, elements, buffers, timeout_s=0.5):
        import iio
        self.ctx = iio.LocalContext()
        self.ctx.set_timeout(round(timeout_s * 1000))
        rx = self.ctx.find_device("cf-ad9361-lpc")
        for i in range(4):
            rx.find_channel(f"voltage{i}", False).enabled = True
        try:
            rx.set_kernel_buffers_count(buffers)
        except (AttributeError, OSError) as e:
            print(f"capture: kernel buffers not set ({e})", flush=True)
        self.buf = iio.Buffer(rx, elements, False)

    def read(self):
        """Next block (numpy int16, 4 components per element); None if nothing within the timeout."""
        try:
            self.buf.refill()
        except OSError as e:
            if e.errno in (110, 11):                 # ETIMEDOUT, EAGAIN: nothing yet
                return None
            raise
        return np.frombuffer(bytes(self.buf.read()), dtype="<i2")

    def close(self):
        del self.buf


# ---------------------------------------------------------------------------------------------------
# Radio (ad9361 driver through sysfs, debugfs and libiio)

class Radio:
    REG_BBPLL, REG_RX_VCO, REG_TX_VCO = 0x05E, 0x247, 0x287

    def __init__(self):
        self._phy = None

    def phy(self):
        if self._phy is None:
            for d in Path("/sys/bus/iio/devices").glob("iio:device*"):
                if (d / "name").read_text().strip() == "ad9361-phy":
                    self._phy = d
                    break
            else:
                raise OSError("no IIO device ad9361-phy")
        return self._phy

    def register(self, addr, val=None):
        f = Path("/sys/kernel/debug/iio") / self.phy().name / "direct_reg_access"
        if val is not None:
            f.write_text(f"0x{addr:03X} 0x{val:02X}\n")
        f.write_text(f"0x{addr:03X}\n")
        return int(f.read_text().strip(), 0)

    def locks(self):
        """(BBPLL, RX synthesizer, TX synthesizer) locked."""
        return (bool(self.register(self.REG_BBPLL) >> 7 & 1), bool(self.register(self.REG_RX_VCO) >> 1 & 1),
                bool(self.register(self.REG_TX_VCO) >> 1 & 1))

    def fs(self):
        return int((self.phy() / "in_voltage_sampling_frequency").read_text())

    def set_fs(self, fs):
        (self.phy() / "in_voltage_sampling_frequency").write_text(f"{fs}\n")

    def lo(self):
        return (int((self.phy() / "out_altvoltage0_RX_LO_frequency").read_text()),
                int((self.phy() / "out_altvoltage1_TX_LO_frequency").read_text()))

    def ensm(self):
        return (self.phy() / "ensm_mode").read_text().strip()

    def ensm_fdd(self):
        """ENSM in pin-controlled FDD (ad9361_txrx_enable.py --fdd), only if it is in ALERT; returns ensm_mode."""
        if self.register(0x017) & 0xF == 0x5:
            self.register(0x014, 0x11)
            ad9361_txrx_enable.enable_pulse(consumer="noded")
            time.sleep(0.01)
        return (self.phy() / "ensm_mode").read_text().strip()

    def apply(self, params):
        """Settings of ad9361_config.py; returns the values read back."""
        import ad9361_config
        import iio
        return ad9361_config.apply_params(iio.LocalContext(), params)

    def dac_dma(self):
        return all(s == tx_wte.DATA_SEL["dma"] for s in tx_wte.write_data_sel("dma"))

    def temperatures(self):
        t = {}
        for key, name in (("ad9361", "ad9361-phy"), ("xadc", "xadc"), ("ad7291", "ad7291")):
            t[key] = None
            try:
                for d in Path("/sys/bus/iio/devices").glob("iio:device*"):
                    if (d / "name").read_text().strip() != name:
                        continue
                    if (d / "in_temp0_input").exists():
                        t[key] = int((d / "in_temp0_input").read_text()) / 1000
                    else:
                        rd = lambda f, x: float((d / f).read_text()) if (d / f).exists() else x
                        t[key] = round((rd("in_temp0_raw", math.nan) + rd("in_temp0_offset", 0.0))
                                       * rd("in_temp0_scale", math.nan) / 1000, 2)
            except (OSError, ValueError):
                pass
        return t


# ---------------------------------------------------------------------------------------------------

def system_tai():
    return time.time() + TAI_UTC


def since_boot():
    """Seconds since the kernel start (the confirmation delay survives a restart of the service)."""
    return time.clock_gettime(time.CLOCK_BOOTTIME)


def read_text(f, default):
    try:
        return Path(f).read_text().strip() or default
    except OSError:
        return default


OVERFLOWS = {("timebase", "ADC_OVF_START"), ("timebase", "ADC_OVF_END"), ("rx_bf", "RX_OVF")}


def group_overflows(entries, fs):
    """A stream that overflows makes ADC_OVF_START and ADC_OVF_END alternate every 8 to 24 samples (about 20 000
    entries/s relayed: the service ran out of memory). The overflows that follow each other less than OVF_GAP_S apart,
    with no other entry in between, become a single entry: the first one of the episode, with repeat (starts:
    ADC_OVF_START, RX_OVF), duration_cycles (sum of the arg of ADC_OVF_END), ts_end and tai_end (last entry of the
    episode). An episode spread over two reads gives one entry per read."""
    out, ep = [], None
    for e in entries:
        if e["type"] != "pl" or (e["src"], e["name"]) not in OVERFLOWS:
            ep = None
            out.append(e)
            continue
        if ep is None or e["ts"] - ep["ts_end"] > OVF_GAP_S * fs:
            ep = dict(e, repeat=0, duration_cycles=0)
            out.append(ep)
        ep["ts_end"], ep["tai_end"] = e["ts"], e["tai"]
        if e["name"] == "ADC_OVF_END":
            ep["duration_cycles"] += e["arg"]
        else:
            ep["repeat"] += 1
    return out


class Node:
    def __init__(self, cfg):
        self.cfg = cfg
        self.radio = Radio()
        self.instance = uuid.uuid4().hex[:8]
        self.host = socket.gethostname()
        self.l_pl = threading.RLock()            # register access
        self.l_state = threading.RLock()         # state, causes, plan
        self.l_log = threading.Lock()            # log buffer
        self.state = "BOOT"
        self.causes = set()
        self.safety = Safety()
        self.tb = self.wte = self.rxbf = None
        self.last_hb = None                      # monotonic of the last accepted heartbeat
        self.epoch = 0
        self.controller = ""
        self.log = collections.deque(maxlen=cfg["monitor"]["log_max"])
        self.n_log = 0
        # bounded like the log; an entry that leaves it before being published is missing for the controller, which
        # sees it (numbers) and catches it up with read_pl_log as long as it is in self.log
        self.to_publish = collections.deque(maxlen=cfg["monitor"]["log_max"])
        self.init_thread = None
        self.full_reinit = True                  # the next exit from SAFE redoes the radio
        self.rf_ready = False                    # RF_INIT done since the last radio settings
        self.t_safe = 0.0
        self.init_msg = ""
        self.plan = None                         # dict of the running plan
        self.plan_stop = threading.Event()
        self.plan_thread = None
        self.stream = None                       # Popen of the VITA-49 stream
        self.capture_thread = None               # reads the RX windows of a plan
        self.pub_rx = None                       # PUB socket of the RX windows (rx_port), used by the capture only
        self.role = cfg["node"].get("role", "radar")    # given by the controller, not kept
        self.cal_version = 0
        self.cal_date = None
        self.cal_source = "file"
        self.radio_read = {}
        self.fs = 0
        self.counter_prev = None                 # (COUNTER, monotonic)
        self.counter_frozen = False
        self.rate_prev = None                    # (COUNTER, monotonic): rate over ≥ 1 s
        self.rate_wrong = False
        self.seen_low = {"ilk": 0, "estop": 0}
        self.lclk_seen = False
        self.stop = threading.Event()
        self.session = {k: dict(cfg[k]) for k in ("radio", "rx", "tx")}
        self.ident = self.read_identity()
        self.boot = dict(bootset=self.ident["bootset"], refclk=self.ident["refclk"], trial=False,
                         update={"state": "none"})
        self.rebooting = False                   # reboot asked (update, refclk, trial not confirmed)

    # --- identity -----------------------------------------------------------------------------------
    def read_identity(self):
        """DNA and BUILD_HASH read in the timebase (AXI bridge, without l_clk), image, slot, boot set and DTB."""
        d = self.cfg["deployment"]
        try:
            dna, ok, h = identity.read(wait=5.0)
        except OSError as e:
            print(f"identity: {e}", flush=True)
            dna, ok, h = 0, False, None
        k = node_update.kernel_args(d)
        return dict(dna=f"{dna:015x}" if ok else "unknown", bit=f"{h:08x}" if h is not None else "unknown",
                    image=read_text(d["image"], "unknown"), sw=VERSION, proto=PROTO, slot=read_text(d["slot"], "0"),
                    refclk=k.get("node.refclk", "xo"), bootset=k.get("node.bootset", "current"))

    def reboot(self, reason):
        """SAFE (cause UPDATE), then reboot of the board 1.5 s later (reply to the controller sent)."""
        with self.l_state:
            if self.rebooting:
                return
            self.rebooting = True
            self.goto("SAFE", self.causes | {"UPDATE"})
        print(f"reboot: {reason}", flush=True)

        def run():
            time.sleep(1.5)
            subprocess.run(self.cfg["deployment"]["reboot"].split())
        threading.Thread(target=run, name="reboot", daemon=True).start()

    def confirm_trial(self):
        """First full initialization while an update is tried: boot set confirmed."""
        if not self.boot["trial"]:
            return
        try:
            self.boot["update"] = node_update.confirm(self.cfg["deployment"])
            self.boot["trial"] = False
            self.inject(INJ_UPDATE, UPD_CONFIRMED)
            print(f"update confirmed: {self.boot['update'].get('active')}", flush=True)
        except node_update.UpdateError as e:
            print(f"confirmation impossible: {e}", flush=True)

    # --- access to the l_clk domain -------------------------------------------------------------------
    def lclk_ok(self):
        """l_clk present (read in safety, AXI domain): condition of any access to timebase, wte, rx_bf."""
        return not self.safety.read(LCLK_STATUS) & 1

    def open_blocks(self):
        if self.tb is None:
            self.tb = Timebase()
            self.wte = tx_wte.Wte()
            self.rxbf = rx_bf.RxBf()

    def inject(self, code, arg):
        """Entry of the PL log, source 15 (dated by COUNTER); without l_clk, software entry only."""
        with self.l_pl:
            if self.tb is not None and self.lclk_ok():
                self.tb.write(LOG_INJECT, code << 16 | (arg & 0xFFFF))
                return
        self.add([dict(type="noded", tai=round(system_tai(), 6), code=code,
                       name=PS_NAMES.get(code, f"0x{code:02X}"), arg=arg & 0xFFFF, error=bool(code & 0x80))])

    def add(self, entries):
        with self.l_log:
            for e in entries:
                e["n"] = self.n_log
                self.n_log += 1
                self.log.append(e)
                self.to_publish.append(e)

    def forcing(self, on):
        self.safety.write(SAFETY_CTRL, 1 if on else 0)

    def cut(self):
        """WTE flushed and cut, rx_bf flushed (without l_clk, the safety forcing is enough)."""
        with self.l_pl:
            if self.tb is not None and self.lclk_ok():
                self.wte.ctrl(0x20)
                self.rxbf.ctrl(1 << 5)

    # --- states ---------------------------------------------------------------------------------------
    def goto(self, state, causes=None):
        with self.l_state:
            if self.stop.is_set() and state != "SAFE":
                # service stopping: a thread still running (initialization) must not leave SAFE, which would lift
                # the safety forcing after the final forcing of main()
                return
            if causes is not None:
                self.causes = set(causes)
            if state == self.state:
                return
            old, self.state = self.state, state
        bits = sum(1 << CAUSES.index(c) for c in self.causes)
        if state == "SAFE":
            self.t_safe = time.monotonic()
            if self.causes & {"LCLK", "COUNTER", "INIT"}:
                self.full_reinit = True
            self.inject(INJ_SAFE, bits)          # the decision first, then the cut (order in the log)
        else:
            self.inject(INJ_STATE, STATES.index(state) << 8 | (bits & 0xFF))
        if state not in READY_STATES:
            self.forcing(True)
            self.plan_stop.set()
            self.plan = None
            self.cut()
            self.stop_stream()
        else:
            self.forcing(False)
        hb = (f", last heartbeat {time.monotonic() - self.last_hb:.2f} s ago"
              if state == "SAFE" and "HEARTBEAT" in self.causes and self.last_hb else "")
        print(f"{old} -> {state}" + (f" ({', '.join(sorted(self.causes))})" if self.causes else "") + hb, flush=True)

    def hb_ok(self):
        return self.last_hb is not None and time.monotonic() - self.last_hb < self.cfg["monitor"]["heartbeat_timeout_s"]

    # --- initialization -------------------------------------------------------------------------------
    def initialize(self, full):
        """BOOT -> REF_LOCK -> TIME_SYNC -> RF_INIT -> CAL; returns None or the cause of the failure."""
        try:
            self.goto("BOOT")
            t0 = time.monotonic()
            while not self.lclk_ok():
                if time.monotonic() - t0 > 30:
                    self.init_msg = "l_clk missing"
                    return "LCLK"
                time.sleep(0.2)
            with self.l_pl:
                self.open_blocks()
            self.goto("REF_LOCK")
            if full:
                # profile first: fs, ENSM in pin-controlled FDD, radio settings. While the ENSM is in ALERT,
                # adc_valid beats at 2 × fs and so does COUNTER: the PPS can only be judged afterwards.
                self.radio.set_fs(self.session["radio"]["fs_hz"])
                time.sleep(0.5)
                mode = self.radio.ensm_fdd()
                if mode != "fdd":
                    self.init_msg = f"ENSM in {mode}"
                    return "INIT"
                params = {"radio": dict(self.cfg["radio"], **self.session["radio"]),
                          "rx": dict(self.cfg["rx"], **self.session["rx"]),
                          "tx": dict(self.cfg["tx"], **self.session["tx"])}
                self.radio_read = self.radio.apply(params)
                time.sleep(self.cfg["monitor"]["radio_settle_s"])
                if not self.radio.dac_dma():
                    self.init_msg = "DAC core not on the DMA"
                    return "INIT"
                t0 = time.monotonic()
                while not self.lclk_ok():
                    if time.monotonic() - t0 > 10:
                        self.init_msg = "l_clk missing after the settings"
                        return "LCLK"
                    time.sleep(0.1)
                # the change of fs above stopped l_clk for a moment: this latched loss is ours, not a fault (without
                # clearing it, a node without PPS, which never reaches RF_INIT, would see it in SAFE and redo the
                # radio forever)
                with self.l_pl:
                    self.safety.write(LCLK_CLEAR, 1)
                    self.safety.write(SAFETY_CLEAR, 0x80)
                self.rf_ready = False                       # radio redone: RF_INIT to be done again
            elif self.radio.ensm() != "fdd":
                self.init_msg = f"ENSM in {self.radio.ensm()} (full reinitialization at the next try)"
                return "INIT"
            if not all(self.radio.locks()):
                self.init_msg = f"PLLs not locked: {self.radio.locks()}"
                return "INIT"
            self.goto("TIME_SYNC")
            self.fs = self.radio.fs()
            with self.l_pl:
                self.tb.write(EXPECTED_FS, self.fs)
                self.tb.write(PERIOD_TOL, round(self.fs * self.cfg["monitor"]["ppm_max"] * 1e-6))
            r = self.time_sync(wait=8.0)
            if r:
                self.init_msg = r
                return "PPS"
            if full or not self.rf_ready:
                # also on a light initialization if RF_INIT was never done since the radio settings (first boot
                # without PPS, then PPS arriving)
                self.goto("RF_INIT")
                s = self.cfg["safety"]
                with self.l_pl:
                    self.tb.write(EXPECTED_FS, self.fs)
                    self.safety.write(SAFE_LEVEL, s["safe_level"])
                    self.safety.write(RF_OUT_FORCE, s["rf_out_force"])
                    self.safety.write(HPA_MASK, s["hpa_mask"])
                    self.safety.write(HPA_TIMEOUT, round(s["hpa_timeout_s"] * AXI_FREQ))
                    self.safety.write(IN_FILTER, min(0xFFFFFFFF, round(s.get("filter_s", 0.001) * AXI_FREQ)))
                    self.safety.write(LCLK_CLEAR, 1)
                    self.safety.write(SAFETY_CLEAR, 0xB0)     # ILK, ESTOP, LCLK set at start-up
                    w = self.cfg["wte"]
                    self.wte.write(tx_wte.CTRL, 0x1 | 0x10 | 0x20)    # wte mode, reset, flush
                    self.wte.write(tx_wte.WDG_MAX, w["wdg_max"])
                    self.wte.write(tx_wte.DUTY_MAX, w["duty_max"])
                    self.wte.write(tx_wte.DUTY_RATE, w["duty_rate"])
                    self.wte.ctrl(0x80)                         # duty-cycle cut cleared
                    self.rxbf.write(rx_bf.CTRL, 0)              # transparent
                    self.rxbf.ctrl(1 << 5 | 1 << 4)
                self.counter_prev = None
                st = self.safety.read(SAFETY_STATUS)
                if st >> 7 & 1:
                    self.init_msg = "loss of l_clk still latched after clearing"
                    return "LCLK"
                if st >> 4 & 3:
                    self.init_msg = f"interlock or emergency stop (SAFETY_STATUS 0x{st:08X})"
                    return "ILK" if st >> 4 & 1 else "ESTOP"
                self.rf_ready = True
            self.goto("CAL")
            r = self.load_cal()
            if r:
                self.init_msg = r
                return "CAL"
            self.init_msg = ""
            return None
        except (OSError, ValueError, KeyError) as e:
            self.init_msg = f"{type(e).__name__}: {e}"
            return "INIT"

    def time_sync(self, wait):
        """PPS present, plausible period, TAI second consistent with the system time (otherwise reloaded at the next
        PPS, at each PPS as long as the difference stays: at start-up, chrony may correct the system time after a
        first load); returns None or a message."""
        t0 = time.monotonic()
        reloaded = None                          # PPS_LATCH of the last load
        while True:
            m = self.measure_time()
            if m is None:
                return "l_clk missing"
            if m["pps_ok"]:
                if abs(m["tai_diff_s"]) < 1.5:
                    return None
                if m["pps_latch"] != reloaded:
                    # second of the next PPS, written far from the edge (TAI loaded at the accepted PPS, without
                    # arming: COUNTER goes on)
                    with self.l_pl:
                        self.tb.write(TAI, m["tai_pps_sys"] + 1)
                        self.tb.write(TAI + 4, (m["tai_pps_sys"] + 1) >> 32)
                    reloaded = m["pps_latch"]
            if time.monotonic() - t0 > wait:
                if m["pps_period"] == 0:
                    return "PPS never received since the bitstream was loaded (PPS_PERIOD = 0)"
                if not m["pps_ok"]:
                    return (f"PPS {'missing' if m['pps_missing'] else 'present'}, period "
                            f"{m['pps_err_ppm']:+.1f} ppm (tolerance ± {self.cfg['monitor']['ppm_max']} ppm)")
                return f"TAI second inconsistent ({m['tai_diff_s']:+.2f} s)"
            time.sleep(0.2)

    def measure_time(self):
        with self.l_pl:
            if self.tb is None or not self.lclk_ok():
                return None
            st = self.tb.read(TB_STATUS)
            c = self.tb.read64(COUNTER)
            mono = time.monotonic()                  # time of the read (the monitor sometimes waits for l_pl)
            t = system_tai()
            latch = self.tb.read64(PPS_LATCH)
            per = self.tb.read(PPS_PERIOD)
            tai = self.tb.read64(TAI)
            fs = self.tb.read(EXPECTED_FS)
        err = (per - fs) / fs * 1e6 if fs else math.inf
        pps_ok = bool(st & 1) and not st >> 1 & 1 and abs(err) <= self.cfg["monitor"]["ppm_max"]
        tai_pps = t - (c - latch) / fs if fs else t
        return dict(status=st, counter=c, mono=mono, tai_sys=t, pps_latch=latch, pps_period=per, tai_pl=tai,
                    pps_ok=pps_ok, pps_seen=bool(st & 1), pps_missing=bool(st >> 1 & 1), pps_err_ppm=round(err, 2),
                    tai_pps_sys=round(tai_pps), tai_diff_s=round(tai - tai_pps, 3))

    def load_cal(self):
        f = Path(self.cfg["cal"]["file"])
        try:
            c = tomllib.loads(f.read_text())
            with self.l_pl:
                for v in (1, 2):
                    e = c[f"rx{v}"]
                    self.rxbf.write(rx_bf.CAL + 8 * (v - 1), rx_bf.weight_word(e["amp"], e["phase_deg"]))
                    self.rxbf.write(rx_bf.CAL + 8 * (v - 1) + 4, rx_bf.delay_word(e["delay"], 15))
        except (OSError, KeyError, ValueError, tomllib.TOMLDecodeError) as e:
            return f"calibration {f}: {e}"
        st = f.stat()
        self.cal_version = int(st.st_mtime)
        self.cal_date = st.st_mtime
        self.cal_source = "file"
        return None

    def start_init(self, full):
        if full:
            self.full_reinit = True

        def run():
            cause = self.initialize(full)
            if not cause:
                self.confirm_trial()
            with self.l_state:
                if not cause:
                    self.full_reinit = False
                    self.counter_prev = self.rate_prev = None
                    self.counter_frozen = self.rate_wrong = False
                if cause == "PPS":
                    # the radio part passed (REF_LOCK, with its own l_clk loss cleared): LCLK, COUNTER and INIT are
                    # cleared by it, only the PPS is missing. Wait for it in SAFE; a light initialization follows
                    # when it comes (with RF_INIT if never done), without redoing the radio
                    print(f"initialization: {cause} ({self.init_msg})", flush=True)
                    self.goto("SAFE", (self.causes - {"LCLK", "COUNTER", "INIT"}) | {"PPS"})
                    self.full_reinit = False
                elif cause:
                    print(f"initialization: {cause} ({self.init_msg})", flush=True)
                    self.goto("SAFE", self.causes | {cause})
                elif not self.hb_ok():
                    self.goto("SAFE", {"HEARTBEAT"})
                else:
                    self.goto("READY", set())
        self.init_thread = threading.Thread(target=run, name="init", daemon=True)
        self.init_thread.start()

    # --- monitor --------------------------------------------------------------------------------------
    def relay(self):
        """Empties the PL log and the evt_in FIFO; entries numbered and dated in TAI."""
        with self.l_pl:
            if self.tb is None or not self.lclk_ok():
                return
            c, t = self.tb.read64(COUNTER), system_tai()
            entries = self.tb.log(LOG_BATCH)
            edges = self.tb.events()
            fs = self.fs or self.tb.read(EXPECTED_FS)
        out = []
        for ts, word in entries:
            src, code, arg = word >> 24, word >> 16 & 0xFF, word & 0xFFFF
            if src == 15:
                name = PS_NAMES.get(code, "LOG_INJECT")
            elif src == 3:
                name = tx_wte.CODES.get(code, f"0x{code:02X}")
            elif src == 4:
                name = sys_timebase.CODES_RXBF.get(code, f"0x{code:02X}")
            else:
                name = sys_timebase.CODES.get(code, f"0x{code:02X}")
            out.append(dict(type="pl", ts=ts, tai=round(t - (c - ts) / fs, 6), src=SOURCES.get(src, str(src)),
                            code=code, name=name, arg=arg, error=bool(code & 0x80)))
        for ts, inp, rising in edges:
            out.append(dict(type="edge", ts=ts, tai=round(t - (c - ts) / fs, 6), input=inp, rising=rising))
        out.sort(key=lambda e: e["ts"])
        out = group_overflows(out, fs)
        if out:
            self.add(out)

    def faults(self, m, st):
        """Causes of SAFE seen in this cycle (except heartbeat and PPS, handled apart)."""
        d = set()
        if self.lclk_seen or st >> 7 & 1:
            d.add("LCLK")
        if self.counter_frozen or self.rate_wrong:
            d.add("COUNTER")
        if st >> 4 & 1:
            d.add("ILK")
        if st >> 5 & 1:
            d.add("ESTOP")
        return d

    def monitor(self, pub):
        s = self.cfg["monitor"]
        t_tele = 0.0
        seq_tele = 0
        self.start_init(True)
        while not self.stop.is_set():
            start = time.monotonic()
            if (self.boot["trial"] and not self.rebooting
                    and since_boot() > self.cfg["deployment"]["confirm_delay_s"]):
                self.inject(INJ_UPDATE_FAILED, FAILED_DELAY)
                self.reboot(f"trial not confirmed {self.cfg['deployment']['confirm_delay_s']} s after the boot")
            st = self.safety.read(SAFETY_STATUS)
            lclk = self.safety.read(LCLK_STATUS)
            self.lclk_seen = bool(lclk & 3)
            # 100 ms cycles where the interlock or the emergency stop is seen at stop (micro-cuts filtered by the
            # safety block included: diagnosis of the wires)
            self.seen_low["ilk"] += not st & 1
            self.seen_low["estop"] += not st >> 1 & 1
            m = None
            if not lclk & 1 and self.tb is not None:
                m = self.measure_time()
                if m is not None:
                    if self.counter_prev is not None:
                        c0, t0 = self.counter_prev
                        dt = m["mono"] - t0
                        if dt >= s["frozen_check_s"]:
                            self.counter_frozen = 0 <= m["counter"] - c0 < s["counter_min"] * self.fs * dt
                            self.counter_prev = (m["counter"], m["mono"])
                    else:
                        self.counter_prev = (m["counter"], m["mono"])
                    if self.rate_prev is not None:
                        c0, t0 = self.rate_prev
                        if m["mono"] - t0 >= 1.0 and self.fs:
                            r = (m["counter"] - c0) / (m["mono"] - t0)
                            # COUNTER at another rate than fs (radio reset by the driver, fs of the device tree):
                            # ± 10 %, wide compared with the jitter of the 100 ms cycle
                            self.rate_wrong = not 0.9 < r / self.fs < 1.1
                            self.rate_prev = (m["counter"], m["mono"])
                    else:
                        self.rate_prev = (m["counter"], m["mono"])
            self.relay()
            if self.stream is not None and self.stream.poll() is not None:
                print(f"VITA-49 stream ended (code {self.stream.returncode})", flush=True)
                self.stream = None
                with self.l_pl:
                    if self.lclk_ok():
                        self.rxbf.write(rx_bf.CTRL, 0)          # rx_bf transparent again
            init_running = self.init_thread is not None and self.init_thread.is_alive()
            with self.l_state:
                state = self.state
                if not init_running and state not in INIT:
                    d = self.faults(m, st)
                    pps_ok = m is not None and m["pps_ok"]
                    pps_lost = m is not None and not m["pps_ok"]       # without l_clk, the PPS is not read
                    if state in READY_STATES + ("DEGRADED",):
                        if not self.hb_ok():
                            d.add("HEARTBEAT")
                        if pps_lost and state in ("ARMED", "RUNNING"):
                            d.add("PPS")
                        if d:
                            self.goto("SAFE", d)
                        elif state == "READY" and pps_lost:
                            self.goto("DEGRADED", {"PPS"})
                        elif state == "DEGRADED" and pps_ok:
                            if self.time_sync(wait=0.0) is None:
                                self.goto("READY", set())
                    elif state == "SAFE":
                        left = set(self.causes)
                        if self.hb_ok():
                            left.discard("HEARTBEAT")
                        if pps_ok:
                            left.discard("PPS")
                        if start - self.t_safe > s["init_retry_s"]:
                            left.discard("INIT")
                        left |= {c for c in ("ILK", "ESTOP") if c in d}
                        # hardware fault that appeared during SAFE (e.g. PPS lost first, then l_clk): kept in the
                        # causes (reported, dated in the log) until the full reinitialization of the exit; the PPS is
                        # only judged afterwards (COUNTER at another rate)
                        new = d & {"LCLK", "COUNTER"} - left
                        if new:
                            left |= new
                            self.full_reinit = True
                            self.inject(INJ_SAFE, sum(1 << CAUSES.index(c) for c in left))
                            print(f"SAFE: {', '.join(sorted(new))} seen, full reinitialization at the exit", flush=True)
                        if self.full_reinit:
                            left.discard("PPS")
                        self.causes = left
                        # LCLK, COUNTER: cleared by the full reinitialization, as soon as l_clk is there
                        if not left - {"LCLK", "COUNTER"} and not lclk & 1:
                            self.start_init(self.full_reinit)
            if start - t_tele >= 1.0:
                t_tele = start
                tele = self.telemetry(m, st, lclk)
                tele["seq"] = seq_tele
                seq_tele += 1
                pub.send_multipart([b"telemetry", json.dumps(tele).encode()])
                self.write_state(tele)
            with self.l_log:
                batch = list(self.to_publish)
                self.to_publish.clear()
            if batch:
                pub.send_multipart([b"pl_log", json.dumps(dict(node=self.host, instance=self.instance,
                                                               entries=batch)).encode()])
            self.stop.wait(max(0.0, s["period_s"] - (time.monotonic() - start)))

    def write_state(self, tele):
        try:
            p = Path(self.cfg["node"]["state_file"])
            tmp = p.with_suffix(".tmp")
            tmp.write_text(json.dumps(tele, indent=1))
            tmp.replace(p)
        except OSError:
            pass

    def update_info(self):
        return dict(self.boot["update"], trial=self.boot["trial"])

    def telemetry(self, m, st, lclk):
        t = dict(node=self.host, instance=self.instance, proto=PROTO, software=VERSION, t_tai=round(system_tai(), 3),
                 identity=self.ident, update=self.update_info(),
                 state=self.state, causes=sorted(self.causes), init_msg=self.init_msg, epoch=self.epoch,
                 hb_age_s=round(time.monotonic() - self.last_hb, 3) if self.last_hb else None,
                 fs=self.fs, log_n=self.n_log - 1,
                 plan=dict(id=self.plan["id"], first_id=(self.plan["nums"] or [None])[0], pushed=self.plan["pushed"],
                           repeat=self.plan["repeat"], changes=len(self.plan["maps"]) - 1) if self.plan else None,
                 role=self.role, capture=self.capture_thread is not None and self.capture_thread.is_alive(),
                 stream=self.stream is not None and self.stream.poll() is None,
                 cal=dict(version=self.cal_version, source=self.cal_source,
                          age_s=round(time.time() - self.cal_date) if self.cal_date else None),
                 safety=dict(status=st, lclk_status=lclk, ilk_ok=st & 1, estop_n=st >> 1 & 1,
                             l_clk=st >> 3 & 1, latched=dict(ilk=st >> 4 & 1, estop=st >> 5 & 1,
                                                             hpa_wdg=st >> 6 & 1, lclk=st >> 7 & 1),
                             forced=st >> 8 & 1, hpa_armed=st >> 10 & 1, outputs=st >> 16 & 0xFF,
                             readback=st >> 24 & 0xFF, seen_low=dict(self.seen_low)))
        if m is not None:
            t["time"] = {k: m[k] for k in ("counter", "pps_seen", "pps_missing", "pps_period", "pps_err_ppm",
                                            "tai_pl", "tai_diff_s")}
            t["counter_frozen"] = self.counter_frozen
            t["rate_wrong"] = self.rate_wrong
            with self.l_pl:
                if self.lclk_ok():
                    n = self.wte.counters()
                    n["invariant"] = n["EVT_ACCEPTED"] == n["EVT_EXECUTED"] + n["EVT_FLUSHED"] + n["QUEUE_LEVEL"]
                    n["STATUS"] = self.wte.read(tx_wte.STATUS)
                    t["wte"] = n
                    t["rx_bf"] = self.rxbf.counters()
                    t["OVF_COUNT"] = self.tb.read(OVF_COUNT)
                    t["LOG_LOST"] = self.tb.read(LOG_LOST)
        try:
            t["temperatures"] = self.radio.temperatures()
            t["lo"] = self.radio.lo()
        except OSError:
            pass
        return t

    # --- plan -----------------------------------------------------------------------------------------
    def load_plan(self, p, waveforms):
        w = self.wte
        w.write(tx_wte.WDG_MAX, p["watchdog"]["wdg_max"])
        w.write(tx_wte.DUTY_MAX, p["duty"]["duty_max"])
        w.write(tx_wte.DUTY_RATE, p["duty"]["duty_rate"])
        pil = p.get("pilot", {"inc": 0, "gain": 0})
        w.write(tx_wte.PIL_INC, pil["inc"])
        w.write(tx_wte.PIL_GAIN, pil["gain"] & 0xFFFF)
        for k, (src, pol, adv, dl) in enumerate(p["rf"]["cfg"]):
            w.rf(k, src, pol, adv, dl)
        w.write(tx_wte.RF_DIRECT, p["rf"]["direct"])
        w.table(1, 0, p["tables"]["pri"])
        w.table(2, 0, p["tables"]["pw"])
        if waveforms:
            w.table(0, 0, [(i & 0xFFFF) << 16 | (q & 0xFFFF) for i, q in struct.iter_unpack("<hh", waveforms)])
        for s in p["slot"]:
            w.slot(s["num"], s["words"])
        eq = p.get("eq", {})
        for v in (0, 1):
            w.eq(v, eq.get(f"tx{v + 1}", tx_wte.EQ_ID))
        rot = p["plan"].get("rotation", 0)
        for j in p.get("cset", []):
            self.write_set("wte", j["num"], j, rot)
        for j in p.get("bset", []):
            self.write_set("rx_bf", j["num"], j, rot)

    def write_set(self, block, num, j, rotation):
        """Channel set of the WTE (TX weight and delay) or beam set of rx_bf, written into the physical set num."""
        lo_rx, lo_tx = self.radio.lo()
        if block == "wte":
            self.wte.cset(num, tx_wte.cset_words(j, lo_tx, self.fs, rotation))
        else:
            for k, m in enumerate(rx_bf.bset_words(j, lo_rx, self.fs, rotation)):
                self.rxbf.write(rx_bf.BSET + 16 * num + 4 * k, m)

    def set_map(self, k):
        """Physical sets of the repetition k: {"wte": {logical: physical}, "rx_bf": {...}}."""
        c = self.plan["maps"][0][1]
        for n, m in self.plan["maps"]:
            if n > k:
                break
            c = m
        return c

    def push(self, p, t_base, k):
        """RX windows then bursts of the repetition k; returns (numbers of the bursts, reason, refusal code)."""
        pl = self.plan
        smap = self.set_map(k)
        new = []
        for i, f in enumerate(pl["windows"]):
            bset = smap["rx_bf"].get(f.get("bset", 0), f.get("bset", 0))
            ok, num, reason = self.rxbf.window(t_base + f["dt"], f["duration"], rx_bf.MODES[f["mode"]], f["decim"],
                                               f.get("raw_cal", 1), f.get("rx_mask", 3), bset)
            if not ok:
                return None, (f"RX window {i} of repetition {k} {reason} (t_open − COUNTER = "
                              f"{t_base + f['dt'] - self.tb.read64(COUNTER)} samples)"), "RX_REFUSED"
            new.append(dict(id=num, t_open=t_base + f["dt"], decim=f["decim"], n=f["duration"] // f["decim"], rep=k,
                            win=i, bset=bset, f=f, csets_wte=dict(smap["wte"])))
        nums = []
        for b in p["burst"]:
            j = b.get("cset", 0)
            ok, num, reason = self.wte.burst(t_base + b["dt"], b["n"], b["pri"], b["pw"], b["slot"], b["channels"],
                                             b["amp"], b["pilot"], b["chain"], smap["wte"].get(j, j),
                                             b.get("t_frac", 0))
            if not ok:
                return None, reason, "WTE_REFUSED"
            nums.append(num)
        for f in new:
            pl["splitter"].add(f)
        return nums, "", ""

    def cmd_plan(self, req):
        p = req["plan"]
        with self.l_state:
            if self.state != "READY":
                raise CmdError("STATE", f"plan refused: node in {self.state}")
            waveforms = check_plan(p, self.fs, self.cfg)
            repeat = req.get("repeat", 1)
            windows, end_rx, elements = plan_windows(p)
            duration = max(plan_duration(p), end_rx)
            period = round(req.get("period_s", 0) * self.fs)
            if windows:
                period = (period + 15) // 16 * 16             # t_open multiples of the decimation
            if repeat > 1 and period < duration:
                raise CmdError("SCHEMA", f"period_s shorter than the plan ({duration / self.fs:.6f} s)")
            if windows and repeat > 1 and end_rx + RX_GAP > period + windows[0]["dt"]:
                raise CmdError("SCHEMA", f"windows: less than {RX_GAP} samples between two repetitions")
            if windows and (self.stream is not None and self.stream.poll() is None):
                raise CmdError("STATE", "plan with RX windows refused: VITA-49 stream running (rx_bf)")
            if self.capture_thread is not None and self.capture_thread.is_alive():
                raise CmdError("STATE", "capture of the previous plan still running")
            horizon = min(req.get("horizon_s", self.cfg["wte"]["horizon_s"]), self.cfg["wte"]["horizon_s"])
            cap = None
            t_prep = time.monotonic()
            with self.l_pl:
                if not self.lclk_ok():
                    raise CmdError("STATE", "l_clk missing")
                if windows:
                    # rx_bf active before the DMA is opened: only the samples of the windows go into it
                    self.rxbf.ctrl(1 << 5 | 1 << 4)
                    self.rxbf.write(rx_bf.CTRL, 1)
                    try:
                        # buffers for two repetitions: the PS may lag one repetition behind
                        cap = RxCapture(DMA_BLOCK, min(MAX_BUFFERS, max(8, -(-2 * elements // DMA_BLOCK) + 4)))
                    except OSError as e:
                        self.rxbf.write(rx_bf.CTRL, 0)
                        raise CmdError("STATE", f"ADI DMA: {e}") from None
                # plan loaded before the lead is checked: the lead is judged just before the push (opening the DMA
                # and loading the tables take tens of ms)
                safety_cut = self.wte.read(tx_wte.STATUS) >> 6 & 3
                if not safety_cut:
                    self.load_plan(p, waveforms)                     # tables, slots, sets: no counter
                prep = (time.monotonic() - t_prep) * 1e3
                c, t = self.tb.read64(COUNTER), system_tai()
                c0 = c + round((req["start_tai"] - t) * self.fs)
                if windows:
                    c0 = (c0 + 15) // 16 * 16
                lead = c0 - c
                reason = code = ""
                if lead < self.cfg["wte"]["lead_min_s"] * self.fs:
                    code, reason = "LATE", (f"start in {lead / self.fs * 1e3:.1f} ms, minimum "
                                            f"{self.cfg['wte']['lead_min_s'] * 1e3:.0f} ms (preparation "
                                            f"{prep:.0f} ms)")
                elif safety_cut:
                    code, reason = "SAFETY", "WTE cut by the safety block"
                if not code:
                    self.wte.write(tx_wte.CTRL, 0x1 | 0x10 | 0x20)       # wte mode, reset, flush
                    # logical sets: identity at the start (sets named by the plan, its bursts, its windows)
                    cw = {j: j for j in [b.get("cset", 0) for b in p["burst"]] + [j["num"] for j in p.get("cset", [])]}
                    cr = {j: j for j in [f.get("bset", 0) for f in windows] + [j["num"] for j in p.get("bset", [])]}
                    self.plan = dict(id=req["id"], c0=c0, repeat=repeat, period=period, duration=duration,
                                     horizon=horizon, end=c0 + (repeat - 1) * period + duration, pushed=0, nums=[],
                                     windows=windows, rotation=p["plan"].get("rotation", 0),
                                     maps=[(0, {"wte": cw, "rx_bf": cr})],
                                     splitter=Splitter() if windows else None, elements=elements, flushed=False)
                    reason, code = self.push_next(p)
                    if reason:
                        self.wte.ctrl(0x20)
                        self.rxbf.ctrl(1 << 5)
                        self.plan = None
                if code:
                    if cap is not None:
                        cap.close()
                        self.rxbf.write(rx_bf.CTRL, 0)
                    self.inject(INJ_REFUSED, REFUSALS[code])
                    if code == "WTE_REFUSED":
                        reason = f"burst refused by the WTE ({reason})"
                    raise CmdError(code, reason)
            self.plan_stop.clear()
            self.goto("ARMED")
            self.inject(INJ_PLAN, self.plan["nums"][0] if self.plan["nums"] else 0)
            if cap is not None:
                self.capture_thread = threading.Thread(target=self.capture, args=(self.plan, cap), name="capture",
                                                       daemon=True)
                self.capture_thread.start()
            self.plan_thread = threading.Thread(target=self.run_plan, args=(p,), name="plan", daemon=True)
            self.plan_thread.start()
            return dict(t_start=c0, lead_s=round(lead / self.fs, 4), preparation_ms=round(prep, 1),
                        end=self.plan["end"], period=period,
                        first_id=self.plan["nums"][0] if self.plan["nums"] else None,
                        pushed=self.plan["pushed"], rx_port=self.cfg["node"]["rx_port"] if windows else None)

    def push_next(self, p):
        """Pushes the repetitions that start within the horizon, WTE queue under 32 descriptors, rx_bf queue free
        enough for the windows of a repetition; returns (refusal reason, code) or ('', '')."""
        pl = self.plan
        c = self.tb.read64(COUNTER)
        n_rx = len(pl["windows"])
        while (pl["pushed"] < pl["repeat"] and self.wte.read(tx_wte.LEVEL) + len(p["burst"]) <= 32
               and (not n_rx or self.rxbf.read(rx_bf.LEVEL) + n_rx <= RX_QUEUE)
               and pl["c0"] + pl["pushed"] * pl["period"] < c + pl["horizon"] * self.fs):
            nums, reason, code = self.push(p, pl["c0"] + pl["pushed"] * pl["period"], pl["pushed"])
            if nums is None:
                return reason, code
            pl["nums"] += nums[:1] if not pl["nums"] else []
            pl["pushed"] += 1
        if n_rx and pl["pushed"] == pl["repeat"] and not pl["flushed"] and self.rxbf.read(rx_bf.LEVEL) < RX_QUEUE:
            # flush window (one DMA block): the last block ends even if elements were lost
            b = pl["windows"][-1]
            t = (pl["c0"] + (pl["repeat"] - 1) * pl["period"] + b["dt"] + b["duration"] + 64 + 15) // 16 * 16
            ok, num, reason = self.rxbf.window(t, PADDING[1], 2, 1, 1, 3, 0)
            if not ok:
                return f"flush window {reason}", "RX_REFUSED"
            pl["splitter"].add(dict(id=num, t_open=t, decim=1, n=PADDING[1], rep=pl["repeat"], win=-1, bset=0,
                                    f=dict(padding=True), csets_wte={}))
            pl["flushed"] = True
        return "", ""

    def run_plan(self, p):
        while not self.plan_stop.wait(0.005 if self.plan and self.plan["horizon"] < 0.2 else 0.05):
            with self.l_state:
                if self.plan is None or self.state not in ("ARMED", "RUNNING"):
                    return
                with self.l_pl:
                    if not self.lclk_ok():
                        continue
                    c = self.tb.read64(COUNTER)
                    reason, _ = self.push_next(p)
                    empty = self.wte.read(tx_wte.LEVEL) == 0
                if reason:
                    print(f"plan {self.plan['id']}: refusal during the plan ({reason})", flush=True)
                if self.state == "ARMED" and c >= self.plan["c0"]:
                    self.goto("RUNNING")
                if c >= self.plan["end"] and empty and self.plan["pushed"] == self.plan["repeat"]:
                    self.inject(INJ_PLAN_END, self.plan["pushed"] & 0xFFFF)
                    self.plan = None
                    self.goto("READY")
                    return

    def capture(self, pl, cap):
        """RX windows of the plan pl read on the ADI DMA, cut by their headers and published on rx_port (topic rx:
        JSON header, then int16 samples: I, Q of RX1 and RX2 in M2, of the beam in M1). Stops after the last window,
        when the plan stops (cancel, SAFE) or without data 1 s after the end."""
        spl = pl["splitter"]
        expected = pl["repeat"] * (len(pl["windows"]) - 1)          # without the padding windows
        returned = published = blocks = 0
        gap_max, t_prev = 0.0, None
        with self.l_pl:
            ovf0 = self.tb.read(OVF_COUNT)
        try:
            while returned < expected and not self.stop.is_set():
                block = cap.read()
                if block is None:
                    if self.plan_stop.is_set():
                        break
                    with self.l_pl:
                        c = self.tb.read64(COUNTER) if self.lclk_ok() else None
                    if c is not None and c > pl["end"] + self.fs:
                        break
                    continue
                t_ready = system_tai()
                blocks += 1
                if t_prev is not None:
                    gap_max = max(gap_max, t_ready - t_prev)
                t_prev = t_ready
                with self.l_pl:
                    c_ready = self.tb.read64(COUNTER) if self.lclk_ok() else None
                    ovf = self.tb.read(OVF_COUNT) - ovf0 if self.lclk_ok() else None
                for f, x in spl.advance(block):
                    g = f["f"]
                    if g.get("padding"):
                        continue
                    returned += 1
                    if x is None:
                        print(f"capture {pl['id']}: repetition {f['rep']}, window {f['win']} truncated "
                              f"({f['received']} elements of {f['n']}, overflows {ovf})", flush=True)
                        continue
                    if g["mode"] == "M1":
                        x = x[:, :2]
                    h = dict(node=self.host, instance=self.instance, plan=pl["id"], rep=f["rep"], win=f["win"],
                             id=f["id"], seq=f.get("seq"), t_open=f["t_open"], duration=g["duration"],
                             decim=g["decim"], mode=g["mode"], raw_cal=g.get("raw_cal", 1), rx_mask=g.get("rx_mask", 3),
                             bset_logical=g.get("bset", 0), bset=f["bset"], csets_wte=f["csets_wte"], n=f["n"],
                             truncated=spl.truncated, ovf=ovf, block=blocks, block_gap_max_s=round(gap_max, 4),
                             counter_ready=c_ready, tai_ready=round(t_ready, 6), tai_sent=round(system_tai(), 6))
                    self.pub_rx.send_multipart([b"rx", json.dumps(h).encode(), np.ascontiguousarray(x).tobytes()])
                    published += 1
        except Exception as e:                       # the service goes on; the plan does not depend on it
            print(f"capture {pl['id']}: {type(e).__name__}: {e}", flush=True)
        finally:
            cap.close()
            with self.l_pl:
                ovf = self.tb.read(OVF_COUNT) - ovf0 if self.tb is not None and self.lclk_ok() else None
                if self.tb is not None and self.lclk_ok() and (self.stream is None or self.stream.poll() is not None):
                    self.rxbf.write(rx_bf.CTRL, 0)              # rx_bf transparent again
                    self.rxbf.ctrl(1 << 5)
            print(f"capture {pl['id']}: {published} windows published of {expected}, {spl.truncated} truncated, "
                  f"{expected - returned} never received; {blocks} blocks, longest gap between two blocks "
                  f"{gap_max * 1e3:.0f} ms; overflows of the ADI DMA {ovf}", flush=True)

    # --- dated coefficients ---------------------------------------------------------------------------
    def cmd_coefs(self, req):
        t_received = system_tai()
        rep = dict(id=req.get("id", ""), tai_received=round(t_received, 6))
        with self.l_state:
            pl = self.plan
            if "plan" in req:
                if pl is None or pl["id"] != req["plan"] or self.state not in ("ARMED", "RUNNING"):
                    raise CmdError("STATE", f"coefs: plan {req['plan']} not running")
                if "cal_rx" in req:
                    raise CmdError("STATE", "cal_rx outside a plan only (CAL_W, CAL_D act at once)")
                if "from_rep" not in req:
                    raise CmdError("SCHEMA", "missing key: from_rep")
                n = req["from_rep"]
                if n >= pl["repeat"]:
                    raise CmdError("SCHEMA", f"from_rep = {n}, the plan has {pl['repeat']} repetitions")
                if n < pl["maps"][-1][0]:
                    raise CmdError("SCHEMA", f"from_rep = {n} before a change already dated ({pl['maps'][-1][0]})")
                with self.l_pl:
                    if not self.lclk_ok():
                        raise CmdError("STATE", "l_clk missing")
                    c = self.tb.read64(COUNTER)
                    rep["counter_received"] = c
                    if n < pl["pushed"]:
                        raise CmdError("LATE", f"repetition {n} already pushed (pushed: 0 to {pl['pushed'] - 1})")
                    # repetitions still to run: from the first one not finished
                    k_min = (max(0, (c - pl["c0"] - pl["duration"]) // pl["period"] + 1) if pl["period"] else 0)
                    kept = [e for e in pl["maps"] if e[0] <= k_min][-1:] + [e for e in pl["maps"] if e[0] > k_min]
                    pl["maps"] = kept
                    new = {b: dict(m) for b, m in pl["maps"][-1][1].items()}
                    for block in ("wte", "rx_bf"):
                        used = {v for _, m in pl["maps"] for v in m[block].values()}
                        free = [k for k in range(15, -1, -1) if k not in used]
                        for j in req.get(block, []):
                            if not free:
                                raise CmdError("SCHEMA", f"{block}: no free set")
                            ph = free.pop(0)
                            self.write_set(block, ph, j, pl["rotation"])
                            new[block][j["num"]] = ph
                    if pl["maps"][-1][0] == n:
                        pl["maps"][-1] = (n, new)
                    else:
                        pl["maps"].append((n, new))
                    rep.update(from_rep=n, t_rep=pl["c0"] + n * pl["period"], last_pushed=pl["pushed"] - 1,
                               physical=new, counter_loaded=self.tb.read64(COUNTER))
                self.inject(INJ_COEFS, n)
            else:
                if self.state not in ("READY", "DEGRADED"):
                    raise CmdError("STATE", f"coefs outside a plan: node in {self.state}")
                with self.l_pl:
                    if not self.lclk_ok():
                        raise CmdError("STATE", "l_clk missing")
                    rep["counter_received"] = self.tb.read64(COUNTER)
                    for block in ("wte", "rx_bf"):
                        for j in req.get(block, []):
                            self.write_set(block, j["num"], j, 0)
                    for v in (1, 2):
                        e = req.get("cal_rx", {}).get(f"rx{v}")
                        if e:
                            self.rxbf.write(rx_bf.CAL + 8 * (v - 1), rx_bf.weight_word(e["amp"], e["phase_deg"]))
                            self.rxbf.write(rx_bf.CAL + 8 * (v - 1) + 4, rx_bf.delay_word(e["delay"], 15))
                    rep["counter_loaded"] = self.tb.read64(COUNTER)
                if req.get("cal_rx"):
                    self.cal_version, self.cal_date, self.cal_source = int(time.time()), time.time(), "node-ctl"
                self.inject(INJ_COEFS, 0xFFFF)
        rep["tai_loaded"] = round(system_tai(), 6)
        return rep

    # --- VITA-49 stream -------------------------------------------------------------------------------
    def cmd_stream(self, req):
        with self.l_state:
            if self.state not in READY_STATES:
                raise CmdError("STATE", f"stream refused: node in {self.state}")
            if self.stream is not None and self.stream.poll() is None:
                raise CmdError("STATE", "stream already running")
            if self.capture_thread is not None and self.capture_thread.is_alive():
                raise CmdError("STATE", "stream refused: RX windows of a plan running (rx_bf)")
            d = Path(tempfile.mkdtemp(prefix="stream_", dir="/tmp"))
            seg = "".join("[[segment]]\n" + "".join(f"{k} = {json.dumps(v)}\n" for k, v in s.items()) + "\n"
                          for s in req["segments"])
            (d / "plan.toml").write_text(seg)
            # 2 channels of the ADI DMA if every segment is in M1 (4 channels in M1: continuous M1 x4 failed in the
            # service); stream stopped at the first overflow, unless stop_on_overflow = 0
            channels = 2 if all(s["mode"] == "M1" for s in req["segments"]) else 4
            args = dict(plan=str(d / "plan.toml"), output=str(d), duration=req["duration_s"], pc=req["pc"],
                        port=req.get("port", 4991), control=0.0, samples_per_packet=req.get("samples_per_packet", 8000),
                        sid=req.get("sid", 0x100), block=1 << 20, channels=channels, pattern=bool(req.get("pattern", 0)),
                        cal_version=self.cal_version, epoch=self.epoch,
                        stop_on_overflow=bool(req.get("stop_on_overflow", 1)))
            self.stream = subprocess.Popen([sys.executable, os.path.abspath(__file__), "--stream-child",
                                            json.dumps(args)])
            return dict(folder=str(d), pc=args["pc"], port=args["port"])

    def stop_stream(self):
        f = self.stream
        if f is None or f.poll() is not None:
            return
        f.send_signal(signal.SIGINT)                 # KeyboardInterrupt: the finally of cmd_stream flushes rx_bf
        try:
            f.wait(3)
        except subprocess.TimeoutExpired:
            f.kill()
        with self.l_pl:
            if self.tb is not None and self.lclk_ok():
                self.rxbf.write(rx_bf.CTRL, 0)
                self.rxbf.ctrl(1 << 5)

    # --- commands -------------------------------------------------------------------------------------
    def handle(self, req, data=b""):
        if not isinstance(req, dict) or "cmd" not in req:
            raise CmdError("SCHEMA", "object with a cmd key expected")
        cmd = req.pop("cmd")
        if cmd not in SCHEMA_CMD:
            raise CmdError("UNKNOWN_KEY", f"unknown command: {cmd}")
        validate(req, SCHEMA_CMD[cmd])
        if data and cmd != "update":
            raise CmdError("SCHEMA", f"{cmd}: unexpected data frame")
        if cmd == "heartbeat":
            age = system_tai() - req["t_tai"]
            fresh = -1.0 < age < self.cfg["monitor"]["hb_max_age_s"]
            if fresh:
                self.last_hb = time.monotonic()
                self.epoch = req["epoch"]
                self.controller = req.get("controller", "")
                self.safety.write(HPA_KICK, 1)          # the only rearming of the HPA watchdog
            return dict(node=self.host, state=self.state, causes=sorted(self.causes), instance=self.instance,
                        log_n=self.n_log - 1, dna=self.ident["dna"], bit=self.ident["bit"], sw=VERSION, proto=PROTO,
                        update=self.update_info(), fresh=fresh, age_s=round(age, 3), role=self.role)
        if cmd == "identity":
            return dict(node=self.host, instance=self.instance, state=self.state, **self.ident, role=self.role,
                        update=self.update_info())
        if cmd == "coefs":
            return self.cmd_coefs(req)
        if cmd == "role":
            with self.l_state:
                if self.state in ("ARMED", "RUNNING"):
                    raise CmdError("STATE", f"role refused during a plan (node in {self.state})")
                previous, self.role = self.role, req["role"]
            self.inject(INJ_ROLE, ROLES.index(self.role))
            self.announce(True)
            print(f"role: {previous} -> {self.role}", flush=True)
            return dict(role=self.role, previous=previous)
        if cmd in ("update", "refclk"):
            with self.l_state:
                if self.state in ("ARMED", "RUNNING"):
                    raise CmdError("STATE", f"{cmd} refused during a plan (node in {self.state})")
                if self.rebooting:
                    raise CmdError("STATE", "reboot already asked")
            try:
                if cmd == "update":
                    if len(data) != req["size"]:
                        raise CmdError("SCHEMA", f"package of {len(data)} bytes, announced {req['size']}")
                    st = node_update.install(self.cfg["deployment"], data, req["sha256"])
                    self.boot["update"] = st
                    self.inject(INJ_UPDATE, UPD_INSTALLED)
                    self.reboot(f"update {st['tried']}")
                    return dict(update=st, reboot_s=1.5)
                node_update.set_refclk(self.cfg["deployment"], req["variant"])
                self.inject(INJ_UPDATE, UPD_REFCLK)
                self.reboot(f"DTB {req['variant']}")
                return dict(refclk=req["variant"], reboot_s=1.5)
            except node_update.UpdateError as e:
                raise CmdError(e.code, str(e)) from None
        if cmd == "status":
            return self.telemetry(self.measure_time(), self.safety.read(SAFETY_STATUS), self.safety.read(LCLK_STATUS))
        if cmd == "read_pl_log":
            with self.l_log:
                first = self.log[0]["n"] if self.log else self.n_log
                k0 = max(0, req["since"] - first)
                batch = list(self.log)[k0:k0 + req.get("max", 5000)]
                return dict(instance=self.instance, first=first, last=self.n_log - 1, entries=batch)
        if cmd == "plan":
            return self.cmd_plan(req)
        if cmd == "cancel":
            with self.l_state:
                if self.state not in ("ARMED", "RUNNING"):
                    raise CmdError("STATE", "no plan running")
                self.plan_stop.set()
                self.cut()
                self.plan = None
                self.goto("READY")
            return {}
        if cmd == "clear":
            self.safety.write(SAFETY_CLEAR, 0x70)
            st = self.safety.read(SAFETY_STATUS)
            with self.l_state:
                if not st >> 4 & 3:
                    self.causes -= {"ILK", "ESTOP"}
            return dict(safety_status=st, cleared=not st >> 4 & 3)
        if cmd == "arm_hpa":
            if self.state not in READY_STATES:
                raise CmdError("STATE", f"HPA not armed: node in {self.state}")
            self.safety.write(HPA_ARM, ARM1)
            self.safety.write(HPA_ARM, ARM2)
            return dict(hpa_armed=self.safety.read(SAFETY_STATUS) >> 10 & 1)
        if cmd in ("calibrate", "configure", "waveform"):
            with self.l_state:
                if self.state not in ("READY", "DEGRADED"):
                    raise CmdError("STATE", f"{cmd} refused: node in {self.state}")
                if cmd == "waveform":
                    q = base64.b64decode(req["iq_b64"])
                    if len(q) % 4 or req["address"] + len(q) // 4 > 32768:
                        raise CmdError("SCHEMA", "waveform: int16 I, Q, within the table of 32 768 samples")
                    with self.l_pl:
                        self.wte.table(0, req["address"], [(i & 0xFFFF) << 16 | (v & 0xFFFF)
                                                           for i, v in struct.iter_unpack("<hh", q)])
                    return dict(samples=len(q) // 4)
                if cmd == "configure":
                    for k in ("radio", "rx", "tx"):
                        self.session[k].update(req.get(k, {}))
                    self.start_init(True)
                    return dict(session=self.session)
                self.start_init(False)
                return {}
        if cmd == "stream":
            return self.cmd_stream(req)
        if cmd == "stream_stop":
            self.stop_stream()
            return {}
        raise CmdError("UNKNOWN_KEY", cmd)

    def commands(self, rep):
        while not self.stop.is_set():
            if not rep.poll(200):
                continue
            frames = rep.recv_multipart()
            raw, data = frames[0], b"".join(frames[1:])
            try:
                reply = self.handle(json.loads(raw), data)
                rep.send(json.dumps(dict(ok=True, **reply)).encode())
            except CmdError as e:
                rep.send(json.dumps(dict(ok=False, error=e.code, message=str(e))).encode())
            except (json.JSONDecodeError, UnicodeDecodeError) as e:
                rep.send(json.dumps(dict(ok=False, error="SCHEMA", message=f"invalid JSON: {e}")).encode())
            except Exception as e:                     # the command thread must never die
                rep.send(json.dumps(dict(ok=False, error="INTERNAL", message=f"{type(e).__name__}: {e}")).encode())

    # --- mDNS announce --------------------------------------------------------------------------------
    def announce(self, active):
        f = Path(self.cfg["node"]["avahi_service"])
        if not active:
            f.unlink(missing_ok=True)
            return
        n = self.cfg["node"]
        i = self.ident
        txt = [f"dna={i['dna']}", f"slot={i['slot']}", f"image={i['image']}", f"bit={i['bit']}", f"sw={VERSION}",
               f"proto={PROTO}", f"refclk={i['refclk']}", f"telemetry={n['telemetry_port']}", f"rx={n['rx_port']}",
               f"role={self.role}", f"instance={self.instance}"]
        f.write_text("<?xml version=\"1.0\" standalone='no'?>\n"
                     "<!DOCTYPE service-group SYSTEM \"avahi-service.dtd\">\n<service-group>\n"
                     "  <name replace-wildcards=\"yes\">noded %h</name>\n  <service>\n"
                     "    <type>_rfnode._tcp</type>\n"
                     f"    <port>{n['command_port']}</port>\n"
                     + "".join(f"    <txt-record>{t}</txt-record>\n" for t in txt)
                     + "  </service>\n</service-group>\n")


def stream_child(args):
    """VITA-49 stream (rx_bf.py stream) in a separate process; the PL log stays with noded (the stream does not
    empty it)."""
    class TimebaseNoLog(Timebase):
        def log(self, max_n=None):
            return []
    rx_bf.Timebase = TimebaseNoLog
    a = argparse.Namespace(**json.loads(args))
    return rx_bf.cmd_stream(rx_bf.RxBf(), a)


def main():
    ap = argparse.ArgumentParser(description="noded: node service")
    ap.add_argument("--config", default="/etc/node/noded.toml")
    ap.add_argument("--stream-child", help=argparse.SUPPRESS)
    a = ap.parse_args()
    if a.stream_child:
        return stream_child(a.stream_child)
    cfg = tomllib.loads(Path(a.config).read_text())
    n = Node(cfg)
    n.forcing(True)                              # nothing radiates before READY
    n.boot = node_update.at_boot(cfg["deployment"])
    if n.boot["message"]:
        print(f"boot: {n.boot['message']}", flush=True)
    if n.boot["message"].startswith("rollback"):
        n.inject(INJ_UPDATE_FAILED, FAILED_ROLLBACK)
    ctx = zmq.Context()
    rep = ctx.socket(zmq.REP)
    rep.bind(f"tcp://*:{cfg['node']['command_port']}")
    pub = ctx.socket(zmq.PUB)
    pub.setsockopt(zmq.SNDHWM, 10000)
    pub.bind(f"tcp://*:{cfg['node']['telemetry_port']}")
    n.pub_rx = ctx.socket(zmq.PUB)                # RX windows of the plans (capture thread only)
    n.pub_rx.setsockopt(zmq.SNDHWM, 10000)
    n.pub_rx.bind(f"tcp://*:{cfg['node']['rx_port']}")

    def on_signal(signum, frame):
        n.stop.set()
    signal.signal(signal.SIGTERM, on_signal)
    signal.signal(signal.SIGINT, on_signal)
    th = threading.Thread(target=n.commands, args=(rep,), name="commands", daemon=True)
    th.start()
    print(f"noded {VERSION}: instance {n.instance}, commands :{cfg['node']['command_port']}, "
          f"telemetry :{cfg['node']['telemetry_port']}", flush=True)
    print(f"identity: {n.host}, DNA {n.ident['dna']}, bitstream {n.ident['bit']}, image {n.ident['image']}, "
          f"boot set {n.ident['bootset']}, DTB {n.ident['refclk']}", flush=True)
    n.announce(True)
    try:
        n.monitor(pub)
    finally:
        n.announce(False)
        n.goto("SAFE", n.causes)
        n.forcing(True)
        th.join(1)
        rep.close(0)
        pub.close(0)
        n.pub_rx.close(0)
        ctx.term()
        print("stop: safety forcing on, WTE flushed", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
