"""Simulated sys_safety: latched causes, forcing, HPA watchdog, from the simulated board (board.WORLD)."""
import time

from _load import export, real
from board import D, WORLD

_m = real("sys_safety")
export(globals(), _m)


class Safety(_m.Safety):
    def __init__(self, name="safety"):
        self.reg = {SAFE_LEVEL: 0, RF_OUT_FORCE: 0xFF, HPA_MASK: 0x20, HPA_TIMEOUT: 100_000_000}

    def read(self, addr):
        M = WORLD
        with M.l:
            if M.hpa_armed and time.monotonic() > M.hpa_t:
                M.hpa_armed = False
                M.hpa_latched = True
            cut = M.safety_cut()
            lc = M.lclk()
            if addr == ID:
                return ID_EXPECTED
            if addr == LCLK_STATUS:
                return int(not lc) | int(M.lclk_latched) << 1
            if addr == SAFETY_STATUS:
                ilk_ok = int(not M.ilk_raw())
                outputs = 0 if cut or M.ilk_raw() else (M.wte.rf_state() if M.wte else 0)
                return (ilk_ok | 1 << 1 | int(lc) << 3 | int(M.ilk_latched) << 4 | int(M.hpa_latched) << 6
                        | int(M.lclk_latched) << 7 | M.safety_ctrl << 8 | int(cut) << 9 | int(M.hpa_armed) << 10
                        | outputs << 16 | outputs << 24)
            if addr == SAFETY_CTRL:
                return M.safety_ctrl
            if addr == IN_FILTER:
                return M.in_filter()
            return self.reg.get(addr, 0)

    def write(self, addr, val):
        M = WORLD
        with M.l:
            if addr == SAFETY_CTRL:
                M.safety_ctrl = val & 1
            elif addr == LCLK_CLEAR:
                if M.lclk():
                    M.lclk_latched = False
            elif addr == SAFETY_CLEAR:
                if val >> 7 & 1 and M.lclk():
                    M.lclk_latched = False
                if val >> 4 & 1 and not M.ilk_raw():
                    M.ilk_latched = False
                if val >> 6 & 1:
                    M.hpa_latched = False
            elif addr == IN_FILTER:
                (D / "in_filter").write_text(str(val))
            elif addr == HPA_KICK:
                if M.hpa_armed:
                    M.hpa_t = time.monotonic() + self.reg[HPA_TIMEOUT] / AXI_FREQ
            elif addr == HPA_ARM:
                if val == ARM2 and M.arm1:
                    M.hpa_armed = True
                    M.hpa_t = time.monotonic() + self.reg[HPA_TIMEOUT] / AXI_FREQ
                M.arm1 = val == ARM1
            else:
                self.reg[addr] = val
