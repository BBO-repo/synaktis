#!/usr/bin/env python3
"""Test of the node service (noded.py) off the board, on a simulated board: initialization, identity, telemetry,
schema refusals, plan with RX windows, dated coefs, cancel, late plan, interlock and clear, heartbeat loss, log,
update and rollback. Prints one OK / FAILED line per check, then PASS or FAIL.

The simulated board (board.py) runs COUNTER in real time, the PPS, l_clk, the PL log, the WTE, safety and the signal
path WTE -> rx_bf; the modules sys_timebase, sys_safety, tx_wte, rx_bf and identity of this folder replace the real
ones (they inherit from them and only simulate the registers). The service and every other module are the real ones.
Needs Python 3.11 or later with numpy and pyzmq (the Python of the board has them); uses the ports 5555 to 5557 of
127.0.0.1. Takes about 15 s on a PC, a few minutes under qemu.

Usage: scenario.py NODE_DIR CONFIG RUN_DIR
  NODE_DIR  folder of the node modules (node/python/ of the repository, or /opt/node)
  CONFIG    configuration of the service (node/config/noded.toml, or /etc/node/noded.toml); its paths are moved into RUN_DIR
  RUN_DIR   working folder, emptied at the start (configuration, simulated U-Boot environment, boot sets, log)
Exit code: 0 PASS, 1 FAIL.
"""
import hashlib
import io
import json
import os
import shutil
import subprocess
import sys
import tarfile
import threading
import time
from pathlib import Path

import zmq

HERE = Path(__file__).resolve().parent
NODE = Path(sys.argv[1]).resolve()
CONFIG = Path(sys.argv[2])
RUN = Path(sys.argv[3]).resolve()
SIM = RUN / "sim"
FS = 15_625_000
TAI_UTC = 37
ok_all = True
proc = None


def note(m):
    print(f"{time.strftime('%H:%M:%S')} {m}", flush=True)


def check(cond, m):
    global ok_all
    ok_all &= bool(cond)
    note(("OK    " if cond else "FAILED ") + m)


def prepare(bootset="current"):
    shutil.rmtree(RUN, ignore_errors=True)
    (RUN / "boot/current").mkdir(parents=True)
    SIM.mkdir()
    cfg = CONFIG.read_text()
    for a, b in (("/etc/avahi/services/noded.service", f"{RUN}/noded.service"),
                 ("/run/noded/state.json", f"{RUN}/state.json"), ("/etc/node/cal_rx.toml", f"{RUN}/cal_rx.toml"),
                 ('"/boot"', f'"{RUN}/boot"'), ("/var/lib/noded/update.json", f"{RUN}/update.json"),
                 ("/etc/node/image", f"{RUN}/image"), ("/etc/node/slot", f"{RUN}/slot"),
                 ("/proc/cmdline", f"{SIM}/cmdline"), ('fw_printenv = "fw_printenv"', f'fw_printenv = "{sys.executable} {HERE}/fw_sim.py printenv"'),
                 ('fw_setenv = "fw_setenv"', f'fw_setenv = "{sys.executable} {HERE}/fw_sim.py setenv"'),
                 ('reboot = "systemctl reboot"', f'reboot = "touch {SIM}/reboot"'),
                 ("radio_settle_s = 3.0", "radio_settle_s = 0.5")):
        assert a in cfg, a
        cfg = cfg.replace(a, b)
    (RUN / "noded.toml").write_text(cfg)
    (RUN / "cal_rx.toml").write_text("[rx1]\namp = 0.999\nphase_deg = 0.0\ndelay = 0.0\n\n"
                                     "[rx2]\namp = 0.884\nphase_deg = -158.3\ndelay = 0.0\n")
    (SIM / "env.json").write_text(json.dumps({"bootlimit": "3", "altbootcmd": "setenv bootset previous; run bootcmd",
                                              "upgrade_available": "0", "bootcount": "0", "refclk": "xo"}))
    (RUN / "image").write_text("sim\n")
    (RUN / "slot").write_text("0\n")
    (SIM / "cmdline").write_text(f"console=ttyPS0,115200 node.bootset={bootset} node.refclk=xo\n")
    (SIM / "dna").write_text("1f2e3d4c5b6a798\n")
    (SIM / "bit").write_text("0e6180d8\n")
    (SIM / "t_boot").write_text(f"{time.time()}\n")


def start():
    global proc
    env = dict(os.environ, SIM_DIR=str(SIM), NODE_DIR=str(NODE), PYTHONUNBUFFERED="1")
    log = open(RUN / "noded.log", "a")
    proc = subprocess.Popen([sys.executable, str(HERE / "run_noded.py"), "--config", str(RUN / "noded.toml")],
                            env=env, stdout=log, stderr=subprocess.STDOUT)


def stop():
    proc.terminate()
    try:
        proc.wait(10)
    except subprocess.TimeoutExpired:
        proc.kill()


class Client:
    def __init__(self, ctx):
        self.ctx = ctx
        self.l = threading.Lock()
        self.sock = None
        self.hb_on = threading.Event()
        self.hb_on.set()
        self.reset()

    def reset(self):
        if self.sock is not None:
            self.sock.close(0)
        self.sock = self.ctx.socket(zmq.REQ)
        self.sock.setsockopt(zmq.RCVTIMEO, 5000)
        self.sock.connect("tcp://127.0.0.1:5555")

    def cmd(self, cmd, data=None, **kw):
        with self.l:
            frames = [json.dumps(dict(cmd=cmd, **kw)).encode()] + ([data] if data is not None else [])
            try:
                self.sock.send_multipart(frames)
                return json.loads(self.sock.recv())
            except zmq.Again:
                self.reset()
                return dict(ok=False, error="TIMEOUT")

    def heartbeats(self, stop_ev):
        while not stop_ev.is_set():
            if self.hb_on.is_set():
                self.cmd("heartbeat", t_tai=time.time() + TAI_UTC, epoch=1, controller="scenario")
            stop_ev.wait(0.5)


def wait_state(c, states, timeout):
    end = time.monotonic() + timeout
    r = {}
    while time.monotonic() < end:
        r = c.cmd("status")
        if r.get("ok") and r["state"] in states:
            return r
        time.sleep(0.2)
    return r


def plan_req(pid, start_in, repeat=3, period_s=0.05, windows=True):
    inc = round(1e6 / FS * 2**32)
    p = {"plan": {"name": "sim", "fs_hz": FS}, "duty": {"duty_max": 1_000_000, "duty_rate": 65536},
         "watchdog": {"wdg_max": 1_562_500}, "rf": {"cfg": [[0, 0, 0, 0]] * 8, "direct": 0},
         "tables": {"pri": [15625], "pw": [1562]}, "slot": [{"num": 0, "words": [0, inc, 0, 0]}],
         "burst": [{"dt": 0, "n": 3, "pri": [0, 1], "pw": [0, 1], "slot": 0, "channels": 1, "pilot": 0, "chain": 0,
                    "amp": 16384, "cset": 0}],
         "cset": [{"num": 0, "amp1": 1.0, "phase1_deg": 0, "delay1": 0, "amp2": 1.0, "phase2_deg": 0, "delay2": 0}]}
    if windows:
        p["window"] = [{"dt": 1008, "duration": 4096, "mode": "M2", "decim": 1}]
    return dict(id=pid, start_tai=time.time() + TAI_UTC + start_in, repeat=repeat, period_s=period_s, plan=p)


def package(version, node_update):
    files = {f: f"{f} {version}".encode() for f in node_update.FILES[1:]}
    man = (f'version = "{version}"\nbit = "abcd{version}"\n[files]\n'
           + "".join(f'"{f}" = "{node_update.sha256(b)}"\n' for f, b in files.items()))
    b = io.BytesIO()
    with tarfile.open(fileobj=b, mode="w") as t:
        for f, data in [("manifest.toml", man.encode())] + list(files.items()):
            i = tarfile.TarInfo(f)
            i.size = len(data)
            t.addfile(i, io.BytesIO(data))
    return b.getvalue()


def main():
    sys.path.insert(0, str(NODE))
    import node_update
    prepare()
    start()
    ctx = zmq.Context()
    c = Client(ctx)
    hb_stop = threading.Event()
    threading.Thread(target=c.heartbeats, args=(hb_stop,), daemon=True).start()
    sub = ctx.socket(zmq.SUB)
    sub.connect("tcp://127.0.0.1:5556")
    sub.setsockopt(zmq.SUBSCRIBE, b"")
    sub_rx = ctx.socket(zmq.SUB)
    sub_rx.connect("tcp://127.0.0.1:5557")
    sub_rx.setsockopt(zmq.SUBSCRIBE, b"rx")
    try:
        r = wait_state(c, ("READY",), 40)
        check(r.get("state") == "READY", f"initialization up to READY (state {r.get('state')}, {r.get('init_msg')})")
        r = c.cmd("identity")
        check(r.get("ok") and r["dna"] == "1f2e3d4c5b6a798" and r["bootset"] == "current" and r["refclk"] == "xo"
              and r["proto"] == 1 and r["sw"] == "1.0", f"identity: {r.get('dna')} {r.get('bootset')} {r.get('refclk')}")
        topics, tele = set(), {}
        end = time.monotonic() + 4
        while time.monotonic() < end and tele.get("state") != "READY":   # older messages queued since the start
            if sub.poll(500):
                t, body = sub.recv_multipart()
                topics.add(t.decode())
                if t == b"telemetry":
                    tele = json.loads(body)
        check("telemetry" in topics and tele["state"] == "READY" and "time" in tele and "safety" in tele,
              f"telemetry topic: state {tele.get('state')}, keys {sorted(tele)[:6]}...")
        svc = (RUN / "noded.service").read_text()
        check("_rfnode._tcp" in svc and "dna=1f2e3d4c5b6a798" in svc, "mDNS announce _rfnode._tcp")
        r = c.cmd("etat")
        check(r.get("error") == "UNKNOWN_KEY", f"old command etat refused: {r.get('error')}")
        r = c.cmd("read_pl_log", depuis=0)
        check(r.get("error") == "UNKNOWN_KEY", f"old key depuis refused: {r.get('error')}")
        r = c.cmd("plan", id="x")
        check(r.get("error") == "SCHEMA", f"missing key refused: {r.get('error')} ({r.get('message')})")

        # plan with RX windows: 3 repetitions, 1 window each, published on rx_port
        r = c.cmd("plan", **plan_req("p1", 0.5))
        check(r.get("ok") and r["rx_port"] == 5557 and r["first_id"] is not None,
              f"plan p1 accepted: lead {r.get('lead_s')} s, first_id {r.get('first_id')} ({r.get('message', '')})")
        got = []
        end = time.monotonic() + 5
        while time.monotonic() < end and len(got) < 3:
            if sub_rx.poll(500):
                _, h, data = sub_rx.recv_multipart()
                got.append((json.loads(h), len(data)))
        hs = [h for h, _ in got]
        check(len(got) == 3 and all(h["mode"] == "M2" and h["n"] == 4096 and h["win"] == 0 for h in hs)
              and all(n == 4096 * 4 * 2 for _, n in got) and [h["rep"] for h in hs] == [0, 1, 2],
              f"RX windows published: {[(h['rep'], h['id'], h['n']) for h in hs]}")
        r = wait_state(c, ("READY",), 5)
        check(r.get("state") == "READY" and r["wte"]["invariant"], "back to READY after the plan, WTE invariant OK")

        # dated coefs during a long plan, then cancel
        r = c.cmd("plan", **plan_req("p2", 0.5, repeat=40, period_s=0.1, windows=False))
        check(r.get("ok"), f"plan p2 accepted ({r.get('message', '')})")
        time.sleep(0.2)
        r = c.cmd("coefs", plan="p2", from_rep=35,
                  wte=[{"num": 0, "amp1": 0.5, "phase1_deg": 90, "delay1": 1.5, "amp2": 0.5, "phase2_deg": 0,
                        "delay2": 0}])
        check(r.get("ok") and r["from_rep"] == 35 and r["physical"]["wte"]["0"] != 0,    # JSON: keys as strings
              f"coefs dated at repetition 35: physical {r.get('physical')} ({r.get('message', '')})")
        r = c.cmd("coefs", plan="p2", from_rep=0, wte=[])
        check(r.get("error") in ("LATE", "SCHEMA"), f"coefs on a repetition already pushed refused: {r.get('error')}")
        r = c.cmd("cancel")
        r2 = c.cmd("status")
        check(r.get("ok") and r2["state"] == "READY", f"cancel: state {r2.get('state')}")

        r = c.cmd("plan", **plan_req("p3", -1.0, windows=False))
        check(r.get("error") == "LATE", f"plan in the past refused: {r.get('error')} ({r.get('message')})")

        # interlock: SAFE (ILK), then clear once the wire is back
        (SIM / "ilk_off").touch()
        r = wait_state(c, ("SAFE",), 5)
        check(r.get("state") == "SAFE" and "ILK" in r["causes"], f"interlock: {r.get('state')} {r.get('causes')}")
        (SIM / "ilk_off").unlink()
        time.sleep(0.5)
        r = c.cmd("clear")
        check(r.get("ok") and r["cleared"], f"clear: cleared {r.get('cleared')}")
        r = wait_state(c, ("READY",), 20)
        check(r.get("state") == "READY", f"back to READY after clear ({r.get('state')})")

        # heartbeat loss
        c.hb_on.clear()
        r = wait_state(c, ("SAFE",), 6)
        check(r.get("state") == "SAFE" and "HEARTBEAT" in r["causes"], f"heartbeat lost: {r.get('causes')}")
        c.hb_on.set()
        r = wait_state(c, ("READY",), 20)
        check(r.get("state") == "READY", f"heartbeat back: {r.get('state')}")

        r = c.cmd("read_pl_log", since=0, max=20000)
        names = {e.get("name") for e in r.get("entries", [])}
        check(r.get("ok") and {"PLAN", "PLAN_END", "TX_START", "SAFE", "STATE"} <= names,
              f"read_pl_log: {r.get('last')} entries, names {sorted(n for n in names if n)[:12]}")

        # update, then a failed trial: the board boots previous/ (simulated U-Boot), rollback
        (RUN / "boot/current/manifest.toml").write_text('version = "0"\nbit = "abcd0"\n')
        p = package("1", node_update)
        r = c.cmd("update", data=p, sha256=hashlib.sha256(p).hexdigest(), size=len(p))
        check(r.get("ok") and r["update"]["state"] == "installed" and r["reboot_s"] == 1.5,
              f"update installed: {r.get('update', {}).get('tried')} ({r.get('message', '')})")
        time.sleep(2.5)
        r = c.cmd("status")
        check((SIM / "reboot").exists() and r["state"] == "SAFE" and "UPDATE" in r["causes"],
              f"reboot asked, state {r.get('state')} {r.get('causes')}")
        env = json.loads((SIM / "env.json").read_text())
        check(env["upgrade_available"] == "1", "U-Boot environment: upgrade_available = 1")
        stop()
        (SIM / "cmdline").write_text("console=ttyPS0,115200 node.bootset=previous node.refclk=xo\n")
        (SIM / "reboot").unlink()
        # this boot runs without PPS at first: the node must wait in SAFE (cause PPS only), without redoing the radio
        (SIM / "pps_off").touch()
        log_start = len(open(RUN / "noded.log").read().splitlines())
        start()
        time.sleep(3)
        r = c.cmd("identity")
        u = r.get("update", {})
        check(r.get("ok") and u.get("state") == "failed" and u.get("tried", {}).get("version") == "1"
              and (RUN / "boot/failed").is_dir(), f"rollback seen at boot: {u}")

        # boot without PPS: SAFE with the cause PPS only, stable (no new initialization while the PPS is missing)
        r = wait_state(c, ("SAFE",), 20)
        time.sleep(15)
        r = c.cmd("status")
        log = open(RUN / "noded.log").read().splitlines()[log_start:]
        check(r.get("state") == "SAFE" and r.get("causes") == ["PPS"] and "PPS never received" in r.get("init_msg", ""),
              f"no PPS: {r.get('state')} {r.get('causes')} ({r.get('init_msg')})")
        check(sum("SAFE -> BOOT" in line for line in log) == 0 and sum("BOOT -> REF_LOCK" in line for line in log) == 1,
              f"no PPS: radio set once, no loop ({sum('BOOT -> REF_LOCK' in line for line in log)} initialization)")
        # the PPS comes: light initialization, with RF_INIT (never done since the radio settings), up to READY
        (SIM / "pps_off").unlink()
        r = wait_state(c, ("READY",), 30)
        log = open(RUN / "noded.log").read().splitlines()[log_start:]
        check(r.get("state") == "READY" and any("TIME_SYNC -> RF_INIT" in line for line in log)
              and sum("BOOT -> REF_LOCK" in line for line in log) == 2,
              f"PPS back: {r.get('state')}, RF_INIT done, {sum('BOOT -> REF_LOCK' in line for line in log)} initializations")
    finally:
        hb_stop.set()
        stop()
        ctx.destroy(0)
    print("\n".join(open(RUN / "noded.log").read().splitlines()[-8:]))
    note("PASS" if ok_all else "FAIL")
    return 0 if ok_all else 1


if __name__ == "__main__":
    sys.exit(main())
