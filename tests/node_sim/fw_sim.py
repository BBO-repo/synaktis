#!/usr/bin/env python3
"""Simulated fw_printenv / fw_setenv on $SIM_DIR/env.json: fw_sim.py printenv | setenv --script F."""
import json
import os
import sys
from pathlib import Path

f = Path(os.environ["SIM_DIR"]) / "env.json"
if not f.exists():
    print("Cannot read environment, using default\nCannot read default environment from file", file=sys.stderr)
    sys.exit(1)
e = json.loads(f.read_text())
if sys.argv[1] == "printenv":
    print("".join(f"{k}={v}\n" for k, v in e.items()), end="")
else:
    for line in Path(sys.argv[3]).read_text().splitlines():
        k, _, v = line.partition("=") if "=" in line else line.partition(" ")
        if v:
            e[k] = v
        else:
            e.pop(k, None)
    f.write_text(json.dumps(e))
