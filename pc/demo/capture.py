#!/usr/bin/env python3
"""Runs a demonstration plan on a node and records its RX windows (pc/demo/plans.py, then pc/demo/plots.py).

Usage: capture.py FOLDER --node H [--atten A1,A2] [--repeat N] [--period S] [--in S] [--timeout S]

Subscribes to the RX windows of the node (port 5557, topic rx), sends heartbeats (so the node is READY even without
node-ctl run; harmless if run is also going), waits for READY, with --atten sets the TX attenuations (configure: full
initialization of the node, about 15 s, kept until the node service restarts) and waits for READY again, sends
FOLDER/plan.toml (start at now + --in), then collects the windows of every repetition. Writes FOLDER/capture.npz: one array per window (w000, w001, …: int16,
n x 4 in M2 = RX1 I, Q, RX2 I, Q; n x 2 in M1 = beam I, Q), the headers of the windows (JSON, key headers) and the
reply of the node to the plan (key reply).
Dependencies: pyzmq, numpy; tomllib or tomli. Exit codes: 0 OK, 1 node missing or not READY, 2 plan refused,
3 windows missing.
"""
import argparse
import base64
import json
import sys
import threading
import time
from pathlib import Path

import numpy as np
import zmq

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "node_ctl"))
from node_ctl import COMMAND_PORT, Client, load_toml, tai  # noqa: E402


def heartbeats(ctx, node, stop):
    c = Client(ctx, node)
    while not stop.is_set():
        c.request(dict(cmd="heartbeat", t_tai=tai(), epoch=1, controller="capture"), 1.0)
        stop.wait(0.5)
    c.s.close(0)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folder", type=Path)
    ap.add_argument("--node", required=True)
    ap.add_argument("--atten", help="TX1,TX2 attenuations in dB, set before the plan (e.g. 30,30)")
    ap.add_argument("--repeat", type=int, default=1)
    ap.add_argument("--period", type=float, default=0.0, help="seconds between two repetitions")
    ap.add_argument("--in", dest="in_s", type=float, default=0.8, help="start in S seconds")
    ap.add_argument("--timeout", type=float, default=10.0)
    a = ap.parse_args()
    host, port = a.node.rsplit(":", 1) if ":" in a.node else (a.node, COMMAND_PORT)
    p = load_toml(a.folder / "plan.toml")
    if "waveforms" in p["tables"]:
        p["tables"]["waveforms_b64"] = base64.b64encode((a.folder / p["tables"].pop("waveforms")).read_bytes()).decode()
    expected = a.repeat * len(p.get("window", []))

    ctx = zmq.Context()
    sub = ctx.socket(zmq.SUB)
    sub.setsockopt(zmq.SUBSCRIBE, b"rx")
    sub.setsockopt(zmq.RCVHWM, 100000)
    sub.connect(f"tcp://{host}:{int(port) + 2}")
    stop = threading.Event()
    threading.Thread(target=heartbeats, args=(ctx, a.node, stop), daemon=True).start()
    c = Client(ctx, a.node)

    def wait_ready(delay):
        end, state = time.monotonic() + 40, None    # a reinitialization takes about 15 s
        time.sleep(delay)
        while time.monotonic() < end and state != "READY":
            time.sleep(0.5)
            r = c.request(dict(cmd="status"), 2.0)
            state = r.get("state") if r else None
        if state != "READY":
            print(f"capture: node {a.node} not READY ({state})", file=sys.stderr)
        return state == "READY"

    try:
        if not wait_ready(0):
            return 1
        if a.atten:
            atten = [float(v) for v in a.atten.split(",")]
            r = c.request(dict(cmd="configure", tx=dict(atten_db=atten)), 5.0)
            if not r or not r.get("ok"):
                print(f"capture: configure refused: {r}", file=sys.stderr)
                return 2
            print(f"configure: ok, TX attenuations {atten} dB")
            if not wait_ready(1.0):                 # leaves READY at once for the reinitialization
                return 1
        req = dict(cmd="plan", id=f"{p['plan']['name']}-{int(time.time())}", start_tai=tai() + a.in_s,
                   repeat=a.repeat, period_s=a.period, plan=p)
        reply = c.request(req, 5.0)
        if not reply or not reply.get("ok"):
            print(f"capture: plan refused: {reply}", file=sys.stderr)
            return 2
        print(f"plan {req['id']}: first burst {reply.get('first_id')}, start in {reply.get('lead_s')} s, "
              f"{expected} windows expected")
        headers, data = [], []
        end = time.monotonic() + a.in_s + a.repeat * max(a.period, 0.01) + a.timeout
        while len(data) < expected and time.monotonic() < end:
            if sub.poll(200):
                _, h, x = sub.recv_multipart()
                h = json.loads(h)
                if h.get("plan") != req["id"]:
                    continue
                headers.append(h)
                data.append(np.frombuffer(x, dtype="<i2").reshape(h["n"], -1))
        arrays = {f"w{k:03d}": d for k, d in enumerate(data)}
        np.savez(a.folder / "capture.npz", headers=json.dumps(headers), reply=json.dumps(reply), **arrays)
        print(f"{a.folder}/capture.npz: {len(data)} windows of {expected}"
              + "".join(f"\n  rep {h['rep']} win {h['win']}: {h['mode']}, {h['n']} samples, t_open {h['t_open']}"
                        for h in headers[:16]))
        return 0 if len(data) == expected else 3
    finally:
        stop.set()
        time.sleep(0.1)
        ctx.destroy(0)


if __name__ == "__main__":
    sys.exit(main())
