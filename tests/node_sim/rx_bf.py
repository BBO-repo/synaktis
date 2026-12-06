"""Simulated rx_bf: queue of 16 windows (ADVANCE, queue full, invalid), counters, beam sets and correction read at
the acceptance; open windows kept for the simulated capture (board.window_signal)."""
from _load import export, real
from board import WORLD

_m = real("rx_bf")
export(globals(), _m)


class RxBf(_m.RxBf):
    def __init__(self):
        self.reg = {}
        for j in range(16):
            self.reg[BSET + 16 * j] = self.reg[BSET + 16 * j + 8] = 0x7FFF0000
        self.reg[CAL] = self.reg[CAL + 8] = 0x7FFF0000
        self.n = dict(ACC=0, DONE=0, FL=0, LATE=0, FULL=0, BAD=0)
        self.queue = []
        self.open = []              # open windows, in order, for the capture
        self.last = 0
        self.seq = 0
        WORLD.rxbf = self

    def _open(self, c):
        while self.queue and self.queue[0]["t_open"] <= c:
            f = self.queue.pop(0)
            self.n["DONE"] += 1
            self.seq = (self.seq + 1) & 0xFFFF
            f["seq"] = self.seq
            if self.reg.get(CTRL, 0) & 1:
                self.open.append(f)

    def read(self, addr):
        if not WORLD.lclk():
            raise RuntimeError("simulated SIGBUS: rx_bf without l_clk")
        with WORLD.l:
            self._open(WORLD.counter())
            v = {ID: ID_EXPECTED, ACCEPTED: self.n["ACC"], DONE: self.n["DONE"], FLUSHED: self.n["FL"],
                 LATE: self.n["LATE"], FULL: self.n["FULL"], BAD: self.n["BAD"], LEVEL: len(self.queue),
                 LAST_ID: self.last, ADVANCE: ADVANCE_VAL}
            return v.get(addr, self.reg.get(addr, 0))

    def write(self, addr, val):
        if not WORLD.lclk():
            raise RuntimeError("simulated SIGBUS: rx_bf without l_clk")
        with WORLD.l:
            c = WORLD.counter()
            self._open(c)
            if addr == CTRL:
                if val >> 4 & 1:
                    self.n = dict(ACC=len(self.queue), DONE=0, FL=0, LATE=0, FULL=0, BAD=0)
                if val >> 5 & 1:
                    self.n["FL"] += len(self.queue)
                    self.queue = []
                self.reg[CTRL] = val & 3
            elif addr == PUSH:
                g = lambda a: self.reg.get(a, 0)
                t = g(T_OPEN) | g(T_OPEN + 4) << 32
                fl = g(FLAGS)
                mode, dec = fl & 3, (1, 2, 4, 0)[fl >> 2 & 3]
                d = g(DURATION)
                if len(self.queue) >= 16:
                    self.n["FULL"] += 1
                elif mode == 0 or dec != 1 or t % dec or d < 4:
                    self.n["BAD"] += 1            # the simulation only does decimation 1
                elif t < c + ADVANCE_VAL:
                    self.n["LATE"] += 1
                else:
                    self.last = (self.last + 1) & 0xFFFF
                    self.n["ACC"] += 1
                    j = fl >> 8 & 0xF
                    self.queue.append(dict(id=self.last, t_open=t, duration=d, mode=mode, decim=dec, flags=fl,
                                           raw_cal=fl >> 4 & 1, rx_mask=fl >> 5 & 3, bset=j,
                                           bset_words=[g(BSET + 16 * j + 4 * k) for k in range(4)],
                                           cal=[g(CAL + 4 * k) for k in range(4)]))
            else:
                self.reg[addr] = val & 0xFFFFFFFF
