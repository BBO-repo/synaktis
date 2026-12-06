"""Simulated identity: DNA and BUILD_HASH read in $SIM_DIR/dna and $SIM_DIR/bit."""
from _load import export, real
from board import D

_m = real("identity")
export(globals(), _m)


def read(name="timebase", wait=0.0):
    return int((D / "dna").read_text(), 16), True, int((D / "bit").read_text(), 16)
