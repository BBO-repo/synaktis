"""Runs node/python/noded.py on the simulated board: Radio replaced, board modules simulated (this folder first on the
path), capture of the ADI DMA simulated (elements built by board.window_signal from the emission of the WTE).
Environment: SIM_DIR (state of the simulated board), NODE_DIR (folder of the real node modules)."""
import os
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(1, os.environ["NODE_DIR"])
import board  # noqa: E402
import noded  # noqa: E402


class SimRadio:
    fs_v = 15_625_000

    def locks(self):
        return (True, True, True)

    def fs(self):
        return self.fs_v

    def set_fs(self, fs):
        with board.WORLD.l:                       # change of fs: l_clk stops (latched loss)
            board.WORLD.lclk_latched = True
        self.fs_v = fs

    def lo(self):
        return (2_853_999_998, 2_853_999_998)

    def ensm_fdd(self):
        return "fdd"

    def ensm(self):
        return "fdd"

    def apply(self, params):
        return params

    def dac_dma(self):
        return True

    def temperatures(self):
        return dict(ad9361=35.0, xadc=55.0, ad7291=34.5)


class SimCapture:
    """ADI DMA stream: 3 earlier elements, then header and samples of each open window, available DMA_LATENCY after
    its end; blocks of `elements` elements."""

    def __init__(self, elements, buffers=8, timeout_s=0.5):
        self.b, self.timeout = elements, timeout_s
        self.stream = [np.array([7, -7, 1, 2] * 3, dtype="<i2")]
        self.n = 3
        board.WORLD.rxbf.open = []

    def read(self):
        M = board.WORLD
        end = time.monotonic() + self.timeout
        while self.n < self.b:
            with M.l:
                c = M.counter()
                M.rxbf._open(c)
                ready = [f for f in M.rxbf.open if f["t_open"] + f["duration"] + board.DMA_LATENCY * board.FS <= c]
            if not ready:
                if time.monotonic() > end:
                    return None
                time.sleep(0.0005)
                continue
            f = ready[0]
            M.rxbf.open.remove(f)
            with M.l:
                x = board.window_signal(f)
            words = [0x5257 << 16 | f["id"], f["seq"] << 16 | (f["flags"] & 0x7F), f["t_open"] & 0xFFFFFFFF,
                     f["t_open"] >> 32]
            h = np.array([[board.s16(m), board.s16(m >> 16)] * 2 for m in words], dtype="<i2")
            self.stream += [h.ravel(), x.ravel()]
            self.n += 4 + len(x)
        allx = np.concatenate(self.stream)
        block, rest = allx[:4 * self.b], allx[4 * self.b:]
        self.stream, self.n = [rest], len(rest) // 4
        return block

    def close(self):
        pass


D = Path(os.environ["SIM_DIR"])
noded.Radio = SimRadio
noded.RxCapture = SimCapture
noded.since_boot = lambda: time.time() - float((D / "t_boot").read_text())
sys.exit(noded.main())
