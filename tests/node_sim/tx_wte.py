"""Simulated tx_wte: queue, dated bursts (TX_START, TX_STOP at a cut), and for the signal path: waveform table,
slots, channel sets, history of the bursts run."""
import numpy as np

from _load import export, real
from board import FS, WORLD

_m = real("tx_wte")
export(globals(), _m)

AV = 285


class Wte(_m.Wte):
    def __init__(self, name="wte"):
        self.reg = {WDG_MAX: 1562500, ADVANCE: AV, DMA_MARK: 0x80008000}
        for j in range(16):
            self.reg[CSET + 16 * j] = self.reg[CSET + 16 * j + 8] = 0x7FFF0000
        self.n = dict(ACC=0, EXE=0, FL=0, LATE=0, FULL=0)
        self.queue = []
        self.running = None
        self.last = 0
        self.tab = {0: {}, 1: {}, 2: {}}
        self.tab_c = np.zeros(32768, complex)
        self.tab_addr = 0
        self.pulses = 0
        self.history = []
        WORLD.wte = self

    def _check(self):
        if not WORLD.lclk():
            raise RuntimeError("simulated SIGBUS: wte without l_clk")

    def rf_state(self):
        c = WORLD.c_last
        if self.running:
            for d, f in self.running[1]:
                if d <= c < f:
                    return 0x02
        return 0

    def advance(self, c):
        M = WORLD
        if M.safety_cut():
            self._flush(c)
            return
        while True:
            if self.running:
                if c >= self.running[3]:
                    self.running = None
                else:
                    return
            if not self.queue:
                return
            r = self.queue[0]
            if r["t"] > c:
                return
            self.queue.pop(0)
            self.n["EXE"] += 1
            M.log.append((r["t"], 3 << 24 | 0x01 << 16 | r["num"]))
            pri, pw = self.tab[1], self.tab[2]
            pulses, t = [], r["t"]
            for k in range(min(r["n"], 100000)):
                p = pri.get(r["pri"][0] + k % r["pri"][1], 2)
                w = min(pw.get(r["pw"][0] + k % r["pw"][1], 0), p)
                pulses.append((t, t + w))
                t += p
            self.pulses += len(pulses)
            self.running = (r["t"], pulses, r["num"], t)
            j = r["wf"] >> 8 & 0xF
            self.history.append(dict(r, pulses=pulses, end=t,
                                     slot=[self.reg.get(SLOT + 16 * (r["wf"] & 0xF) + 4 * k, 0) for k in range(4)],
                                     channels=r["wf"] >> 16 & 3, cset=j,
                                     cset_words=[self.reg.get(CSET + 16 * j + 4 * k, 0) for k in range(4)]))
            self.history = [h for h in self.history if h["end"] > c - 2 * FS]

    def _flush(self, c):
        M = WORLD
        if self.running:
            M.log.append((c, 3 << 24 | 0x02 << 16 | self.running[2]))
            for h in self.history:                      # emission cut: pulses truncated
                h["pulses"] = [(d, min(f, c)) for d, f in h["pulses"] if d < c]
            self.running = None
        self.n["FL"] += len(self.queue)
        self.queue = []

    def read(self, addr):
        self._check()
        WORLD.counter()
        st = int(self.running is not None) | int(not self.queue) << 1 | int(WORLD.safety_cut()) << 6
        val = {ID: ID_EXPECTED, STATUS: st, ACCEPTED: self.n["ACC"], EXECUTED: self.n["EXE"], FLUSHED: self.n["FL"],
               LATE: self.n["LATE"], FULL: self.n["FULL"], LEVEL: len(self.queue), LAST_ID: self.last,
               PULSES: self.pulses}
        return val.get(addr, self.reg.get(addr, 0))

    def write(self, addr, val):
        self._check()
        c = WORLD.counter()
        with WORLD.l:
            if addr == CTRL:
                if val & 0x10:
                    self.n = dict(ACC=len(self.queue), EXE=0, FL=0, LATE=0, FULL=0)
                if val & 0x20:
                    self._flush(c)
                self.reg[CTRL] = val & 3
            elif addr == TAB_ADDR:
                self.tab_addr = val
            elif addr == TAB_DATA:
                sel, a = self.tab_addr >> 16, self.tab_addr & 0x7FFF
                self.tab[sel][a] = val
                if sel == 0:
                    i, q = val >> 16 & 0xFFFF, val & 0xFFFF
                    self.tab_c[a] = complex(i - 65536 if i & 0x8000 else i, q - 65536 if q & 0x8000 else q) / 32768
                self.tab_addr = sel << 16 | (a + 1)
            elif addr == PUSH:
                g = lambda a: self.reg.get(a, 0)
                t = g(T_START) | g(T_START + 4) << 32
                if len(self.queue) >= 64:
                    self.n["FULL"] += 1
                    WORLD.log.append((c, 3 << 24 | 0x82 << 16))
                elif t < c + AV or WORLD.safety_cut():
                    self.n["LATE"] += 1
                    WORLD.log.append((c, 3 << 24 | 0x81 << 16 | min(0xFFFF, max(0, c + AV - t))))
                else:
                    self.last = (self.last + 1) & 0xFFFF
                    self.n["ACC"] += 1
                    pri, pw = g(PRI_TAB), g(PW_TAB)
                    self.queue.append(dict(t=t, n=g(N_PULSES), pri=(pri & 0x3FF, (pri >> 16) + 1),
                                           pw=(pw & 0x3FF, (pw >> 16) + 1), num=self.last, wf=g(WF),
                                           amp=g(AMP) & 0xFFFF))
            else:
                self.reg[addr] = val & 0xFFFFFFFF
