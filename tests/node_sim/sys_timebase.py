"""Simulated sys_timebase: registers computed from the simulated board (board.WORLD)."""
from _load import export, real
from board import FS, WORLD

_m = real("sys_timebase")
export(globals(), _m)


class Timebase(_m.Timebase):
    def __init__(self, name="timebase"):
        self.reg = {k: 0 for k in range(0, 0x100, 4)}
        self.reg[EXPECTED_FS] = FS
        self.reg[PERIOD_TOL] = 1600
        self.hi = {}

    def read(self, addr):
        M = WORLD
        if not M.lclk():
            raise RuntimeError("simulated SIGBUS: timebase read without l_clk")
        with M.l:
            c = M.counter()
            if addr == ID:
                return ID_EXPECTED
            if addr == STATUS:
                return int(M.pps_seen) | int(M.missing(c)) << 1
            if addr in (COUNTER, PPS_LATCH, TAI):
                v = {COUNTER: c, PPS_LATCH: M.pps_latch, TAI: M.tai}[addr]
                self.hi[addr] = v >> 32
                return v & 0xFFFFFFFF
            if addr in (COUNTER + 4, PPS_LATCH + 4, TAI + 4):
                return self.hi.get(addr - 4, 0)
            if addr == PPS_PERIOD:
                return M.pps_period
            if addr == LOG_STATUS:
                return (len(M.log) & 0x7FF) | (0 if M.log else 1 << 16)
            if addr == LOG_TS:
                self.hi[LOG_TS] = M.log[0][0] >> 32
                return M.log[0][0] & 0xFFFFFFFF
            if addr == LOG_TS + 4:
                return self.hi.get(LOG_TS, 0)
            if addr == LOG_ENTRY:
                return M.log[0][1]
            if addr == EVT_STATUS:
                return len(M.evt)
            if addr == EVT_TS:
                self.hi[EVT_TS] = M.evt[0][0] >> 32
                return M.evt[0][0] & 0xFFFFFFFF
            if addr == EVT_TS + 4:
                return self.hi.get(EVT_TS, 0)
            if addr == EVT_SRC:
                return M.evt[0][1] | M.evt[0][2] << 8
            if addr == LOG_LOST:
                return M.log_lost
            return self.reg.get(addr, 0)

    def write(self, addr, val):
        M = WORLD
        if not M.lclk():
            raise RuntimeError("simulated SIGBUS: timebase write without l_clk")
        with M.l:
            c = M.counter()
            if addr == LOG_POP:
                if M.log:
                    M.log.pop(0)
            elif addr == EVT_SRC:
                if M.evt:
                    M.evt.pop(0)
            elif addr == LOG_INJECT:
                M.log.append((c, 15 << 24 | (val & 0xFFFFFF)))
                M.log.sort(key=lambda e: e[0])
            elif addr == TAI:
                M.tai_load = (M.tai_load or 0) & ~0xFFFFFFFF | val
            elif addr == TAI + 4:
                M.tai_load = (M.tai_load or 0) & 0xFFFFFFFF | val << 32
            else:
                self.reg[addr] = val

    def read64(self, addr):
        lo = self.read(addr)
        return self.read(addr + 4) << 32 | lo
