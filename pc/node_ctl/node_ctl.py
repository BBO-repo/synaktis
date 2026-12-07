#!/usr/bin/env python3
"""node-ctl: controller of the nodes, on the PC (protocol 1 of noded).

Usage: node_ctl.py [--interface IP] COMMAND [options]

  discover                                  nodes announced over mDNS (_rfnode._tcp)
  run -o FOLDER [--node H] [--duration S] [--compat F]
                                            controller: discovery, heartbeat (every 0.5 s), slots, array epoch,
                                            telemetry and PL log of each node in JSON Lines, catch-up of the log by
                                            read_pl_log; versions (identity) checked against the compatibility
                                            matrix F (compat.toml next to this script), duplicate DNA and MAC
                                            refused: a refused node gets no heartbeat (it stays in SAFE)
  listen --node H [--duration S]            telemetry only (no heartbeat: does not keep the node out of SAFE)
  status --node H                           full telemetry, once
  plan FOLDER --node H [--in S] [--repeat N] [--period S] [--unknown-key]
                                            FOLDER/plan.toml sent to the node, start at now + S (TAI); its waveform
                                            file (tables.waveforms) is sent inline
  cancel | clear | arm-hpa | calibrate --node H
  stream PLAN.toml --node H --duration S [--port P] [--pattern] [--budget F] [--over-budget] [--no-stop-on-overflow]
                                            VITA-49 stream (segments) to this PC; refused (code 2, nothing sent) if a
                                            segment goes over the rate budget of its mode (F, default budget.toml
                                            next to this script); --over-budget and --no-stop-on-overflow: tests
  identity --node H                         DNA, versions, boot set and DTB, state of the last update
  update PACKAGE.tar --node H [--wrong-sha256]
                                            package of pc/update_package.py sent with its sha256 (wrong: test); the
                                            node installs it and reboots
  refclk xo|extref --node H                 DTB variant at the next boot; the node reboots
  role radar|cal --node H                   role of the node (no effect on the PL)
  raw JSON --node H                         any request

run writes into FOLDER: ctl.jsonl (events of the controller: presence, epoch, states, replies), telemetry_<node>.jsonl,
pl_log_<node>.jsonl (relayed PL log, one entry per line, numbers continuous per instance of noded). Slots of the
nodes: nodes.toml next to this script.

A node is written HOST or HOST:PORT (command port; telemetry on PORT + 1).
Dependencies: pyzmq; tomllib (Python 3.11 or later) or tomli. Exit codes: 0 OK, 1 node missing or no reply,
2 command refused.
"""
import argparse
import base64
import hashlib
import json
import socket
import struct
import sys
import threading
import time
from pathlib import Path

import zmq

try:
    import tomllib
except ImportError:                          # Python 3.10 (Ubuntu 22.04): package python3-tomli
    import tomli as tomllib

TAI_UTC = 37
COMMAND_PORT = 5555
SERVICE = "_rfnode._tcp.local"
HB_PERIOD = 0.5
ABSENT_S = 3.0
ACTIVE = ("READY", "ARMED", "RUNNING")
IDENT_PERIOD = 5.0                       # refused node: versions read again every 5 s
HERE = Path(__file__).resolve().parent


def tai():
    return time.time() + TAI_UTC


def load_toml(path):
    return tomllib.loads(Path(path).read_text(encoding="utf-8"))


# ---------------------------------------------------------------------------------------------------
# mDNS / DNS-SD: PTR query in "legacy unicast" (source port other than 5353, RFC 6762 § 6.7): avahi answers
# straight to the sending port; nothing to install and no need to bind port 5353.

def dns_name(n):
    return b"".join(bytes([len(p)]) + p.encode() for p in n.rstrip(".").split(".")) + b"\0"


def read_name(m, i):
    parts, jumped, end = [], False, None
    while True:
        n = m[i]
        if n == 0:
            i += 1
            break
        if n & 0xC0 == 0xC0:
            if not jumped:
                end = i + 2
            i = (n & 0x3F) << 8 | m[i + 1]
            jumped = True
            continue
        parts.append(m[i + 1:i + 1 + n].decode(errors="replace"))
        i += 1 + n
    return ".".join(parts), (end if jumped else i)


def parse_mdns(m):
    """Records of a reply: [(name, type, data)]."""
    nq, na, ns, nar = struct.unpack_from(">4H", m, 4)
    i = 12
    for _ in range(nq):
        _, i = read_name(m, i)
        i += 4
    rr = []
    for _ in range(na + ns + nar):
        name, i = read_name(m, i)
        typ, _, _, length = struct.unpack_from(">HHIH", m, i)
        i += 10
        d = m[i:i + length]
        if typ == 12:
            v = read_name(m, i)[0]
        elif typ == 33:
            v = (struct.unpack_from(">HHH", m, i)[2], read_name(m, i + 6)[0])
        elif typ == 16:
            v, k = {}, 0
            while k < length:
                e = d[k + 1:k + 1 + d[k]].decode(errors="replace")
                k += 1 + d[k]
                if "=" in e:
                    v[e.split("=", 1)[0]] = e.split("=", 1)[1]
        elif typ == 1:
            v = socket.inet_ntoa(d)
        else:
            v = d
        rr.append((name, typ, v))
        i += length
    return rr


def discover(interface, target=("224.0.0.251", 5353), duration=1.5):
    """Announced nodes; empty list if the node network is unavailable (cable unplugged: the interface of the PC
    loses its address)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    q = struct.pack(">6H", 0x5252, 0, 1, 0, 0, 0) + dns_name(SERVICE) + struct.pack(">HH", 12, 1)
    rr = []
    try:
        s.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 255)
        if interface:
            s.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(interface))
            s.bind((interface, 0))
        end = time.monotonic() + duration
        s.sendto(q, target)
        resend = time.monotonic() + duration / 2
        while time.monotonic() < end:
            s.settimeout(max(0.01, min(end, resend) - time.monotonic()))
            try:
                m, _ = s.recvfrom(9000)
                rr += parse_mdns(m)
            except socket.timeout:
                if time.monotonic() >= resend:
                    s.sendto(q, target)
                    resend = end
            except (struct.error, IndexError):
                continue
    except OSError as e:
        print(f"discovery impossible on {interface} ({e})", file=sys.stderr)
        return []
    finally:
        s.close()
    nodes = {}
    for name, typ, v in rr:
        if typ == 12 and name == SERVICE:
            nodes.setdefault(v, {"dns_instance": v})
    for name, typ, v in rr:
        if name in nodes:
            if typ == 33:
                nodes[name].update(port=v[0], host=v[1])
            elif typ == 16:
                nodes[name]["txt"] = v
    addr = {name: v for name, typ, v in rr if typ == 1}
    out = []
    for n in nodes.values():
        if "host" not in n:
            # reply without additional records: host name taken from the instance name ("noded <host>"), default
            # port, address through nss-mdns
            n.update(host=n["dns_instance"].split(".")[0].split()[-1] + ".local", port=COMMAND_PORT)
            try:
                addr[n["host"]] = socket.gethostbyname(n["host"])
            except OSError:
                pass
        n["ip"] = addr.get(n["host"])
        n["name"] = n["host"].split(".")[0]
        out.append(n)
    return out


# ---------------------------------------------------------------------------------------------------

class Client:
    """REQ to the command port of a node; socket made again after a timeout (Lazy Pirate)."""

    def __init__(self, ctx, host, port=COMMAND_PORT):
        if ":" in host:
            host, port = host.rsplit(":", 1)
        self.ctx, self.url = ctx, f"tcp://{host}:{port}"
        self.s = None
        self.pending = None                  # monotonic time of an asynchronous request in flight
        self._open()

    def _open(self):
        if self.s is not None:
            self.s.close(0)
        self.s = self.ctx.socket(zmq.REQ)
        self.s.setsockopt(zmq.LINGER, 0)
        self.s.connect(self.url)
        self.pending = None

    def request(self, d, timeout=2.0, data=None):
        """Synchronous request, with an optional data frame; None without reply."""
        if self.pending is not None:
            self._open()
        if data is None:
            self.s.send(json.dumps(d).encode())
        else:
            self.s.send_multipart([json.dumps(d).encode(), data])
        if self.s.poll(int(timeout * 1000)):
            return json.loads(self.s.recv())
        self._open()
        return None

    def send(self, d):
        self.s.send(json.dumps(d).encode())
        self.pending = time.monotonic()

    def reply(self, timeout):
        """Reply of an asynchronous request, or None; socket made again after the timeout."""
        if self.pending is None:
            return None
        if self.s.poll(0):
            self.pending = None
            return json.loads(self.s.recv())
        if time.monotonic() - self.pending > timeout:
            self._open()
        return None


def slots():
    f = HERE / "nodes.toml"
    return load_toml(f).get("node", {}) if f.exists() else {}


def mac_of(dna):
    """MAC derived from the DNA, as identity.py on the board."""
    return "02:5a:" + ":".join(f"{o:02x}" for o in hashlib.sha256(dna.encode()).digest()[:4])


def accepts(values, v):
    return values is None or "*" in values or str(v) in [str(x) for x in values]


def incompatibility(rules, ident):
    """'' if a line of the matrix accepts the protocol, the software and the bitstream together, else the reason."""
    if any(all(accepts(r.get(k), ident.get(k)) for k in ("proto", "sw", "bit")) for r in rules):
        return ""
    return f"proto {ident.get('proto')}, sw {ident.get('sw')}, bit {ident.get('bit')}: no line of the matrix"


class Controller:
    def __init__(self, a):
        self.a = a
        self.ctx = zmq.Context()
        self.out = Path(a.o)
        self.out.mkdir(parents=True, exist_ok=True)
        self.f_ctl = open(self.out / "ctl.jsonl", "a", encoding="utf-8")
        self.nodes = {}
        self.epoch = a.epoch
        self.active = set()
        self.slots = slots()
        self.sub = self.ctx.socket(zmq.SUB)
        self.sub.setsockopt(zmq.SUBSCRIBE, b"")
        self.sub.setsockopt(zmq.RCVHWM, 100000)
        self.pc_ip = a.interface
        self.alias = {}                          # host name announced by the node -> name in the controller
        self.f_compat = Path(a.compat or HERE / "compat.toml")
        self.compat = load_toml(self.f_compat).get("compatible", [])
        self.stop = threading.Event()
        self.quiet = False                       # no status line every 5 s

    def evt(self, what, **d):
        e = dict(t_tai=round(tai(), 3), evt=what, epoch=self.epoch, **d)
        self.f_ctl.write(json.dumps(e, ensure_ascii=False) + "\n")
        self.f_ctl.flush()
        print(f"{time.strftime('%H:%M:%S')} {what} " + " ".join(f"{k}={v}" for k, v in d.items()), flush=True)

    def add(self, name, host, port=COMMAND_PORT, port_tele=None):
        if name in self.nodes:
            return
        if ":" in host:
            host, port = host.rsplit(":", 1)
            port = int(port)
        port_tele = port_tele or port + 1
        n = dict(name=name, host=host, port=port, client=Client(self.ctx, host, port), present=False, state=None,
                 instance=None, last=None, last_n=-1, f_log=open(self.out / f"pl_log_{name}.jsonl", "a"),
                 f_tele=open(self.out / f"telemetry_{name}.jsonl", "a"), hb=0.0, slot=self.slots.get(name, "?"),
                 compatible=None, ident=None, reason="", update=None)
        self.nodes[name] = n
        self.sub.connect(f"tcp://{host}:{port_tele}")
        self.evt("registered", node=name, host=host, slot=n["slot"])

    def update_epoch(self):
        active = {k for k, n in self.nodes.items() if n["present"] and n["compatible"] and n["state"] in ACTIVE}
        if active != self.active:
            self.epoch += 1
            self.active = active
            self.evt("array_epoch", active=sorted(active))

    def log(self, n, instance, entries):
        if instance != n["instance"]:
            if n["instance"] is not None:
                self.evt("new_instance", node=n["name"], previous=n["instance"], instance=instance)
            n["instance"], n["last_n"] = instance, -1
        for e in entries:
            if e["n"] <= n["last_n"]:
                continue
            if e["n"] != n["last_n"] + 1:
                return False                            # gap: catch-up
            e = dict(node=n["name"], instance=instance, **e)
            n["f_log"].write(json.dumps(e, ensure_ascii=False) + "\n")
            n["last_n"] = e["n"]
        n["f_log"].flush()
        return True

    def catch_up(self, n):
        c = Client(self.ctx, n["host"], n["port"])
        try:
            while True:
                r = c.request(dict(cmd="read_pl_log", since=n["last_n"] + 1 if n["instance"] else 0), 3.0)
                if not r or not r.get("ok"):
                    return
                if r["instance"] != n["instance"]:
                    self.log(n, r["instance"], [])
                    continue
                if r["first"] > n["last_n"] + 1:
                    self.evt("log_lost", node=n["name"], first=n["last_n"] + 1, last=r["first"] - 1)
                    n["last_n"] = r["first"] - 1
                if not r["entries"]:
                    return
                before = n["last_n"]
                self.log(n, r["instance"], r["entries"])
                self.evt("catch_up", node=n["name"], entries=n["last_n"] - before, up_to=n["last_n"])
                if n["last_n"] >= r["last"]:
                    return
        finally:
            c.s.close(0)

    def identify(self, n, r):
        """Versions and DNA of the node against the matrix and the other nodes; state of the update."""
        ident = {k: r.get(k) for k in ("dna", "bit", "sw", "proto")}
        if ident != n["ident"] or n["compatible"] is None:
            n["ident"] = ident
            reason = incompatibility(self.compat, ident)
            for m in self.nodes.values():
                if m is n or not m["ident"] or ident["dna"] in (None, "unknown"):
                    continue
                if m["ident"]["dna"] == ident["dna"]:
                    reason = f"DNA {ident['dna']} already announced by {m['name']}"
                elif mac_of(m["ident"]["dna"]) == mac_of(ident["dna"]):
                    reason = f"MAC {mac_of(ident['dna'])} already taken by {m['name']}"
            if reason and (n["compatible"] is not False or reason != n["reason"]):
                self.evt("refused", node=n["name"], reason=reason, **ident)
            elif not reason and n["compatible"] is not True:
                self.evt("compatible", node=n["name"], **ident)
            n["compatible"], n["reason"] = not reason, reason
        if "update" in r and r["update"] != n["update"]:
            n["update"] = r["update"]
            self.evt("update", node=n["name"], bootset=r.get("bootset"), refclk=r.get("refclk"), **r["update"])

    def turn(self):
        now = time.monotonic()
        for n in self.nodes.values():
            r = n["client"].reply(1.0)
            if r is not None and r.get("ok"):
                n["last"] = now
                self.alias[r["node"]] = n["name"]
                if not n["present"]:
                    n["present"] = True
                    self.evt("present", node=n["name"], state=r["state"], instance=r["instance"])
                if r["state"] != n["state"]:
                    self.evt("state", node=n["name"], state=r["state"], causes=r.get("causes", []))
                    n["state"] = r["state"]
                n["causes"] = r.get("causes", [])
                if "log_n" in r and (r["instance"] != n["instance"] or r["log_n"] > n["last_n"]):
                    self.catch_up(n)
                self.identify(n, r)                      # heartbeat and identity carry versions and update
            # refused node: asked every IDENT_PERIOD s only, absent after a request without reply
            silence_max = ABSENT_S if n["compatible"] else IDENT_PERIOD + ABSENT_S
            if n["present"] and (n["last"] is None or now - n["last"] > silence_max):
                n["present"] = False
                self.evt("absent", node=n["name"], silence_s=round(now - (n["last"] or 0), 2))
            if n["client"].pending is None:
                if n["compatible"] and now - n["hb"] >= HB_PERIOD:
                    n["hb"] = now
                    n["client"].send(dict(cmd="heartbeat", t_tai=tai(), epoch=self.epoch, controller=self.pc_ip or ""))
                elif not n["compatible"] and now - n["hb"] >= (HB_PERIOD if n["compatible"] is None else IDENT_PERIOD):
                    n["hb"] = now
                    n["client"].send(dict(cmd="identity"))   # no heartbeat: a refused node stays in SAFE
        self.update_epoch()

    def run(self):
        if self.a.node:
            for h in self.a.node:
                host = h.rsplit(":", 1)[0]
                # name: the host name without its domain (node-e214197b.local -> node-e214197b), or the IP address
                self.add(host if host.replace(".", "").isdigit() else host.split(".")[0], h)
        end = time.monotonic() + self.a.duration if self.a.duration else None
        t_disc = t_show = 0.0
        try:
            while (end is None or time.monotonic() < end) and not self.stop.is_set():
                if not self.a.node and time.monotonic() - t_disc > 10:
                    t_disc = time.monotonic()
                    for d in discover(self.a.interface):
                        self.add(d["name"], d["ip"] or d["host"], d["port"],
                                 int(d.get("txt", {}).get("telemetry", d["port"] + 1)))
                self.turn()
                while self.sub.poll(50):
                    topic, body = self.sub.recv_multipart()
                    m = json.loads(body)
                    n = self.nodes.get(self.alias.get(m.get("node")))
                    if n is None:
                        continue
                    if topic == b"telemetry":
                        n["f_tele"].write(json.dumps(m) + "\n")
                        n["f_tele"].flush()
                        n["tele"] = m
                    elif topic == b"pl_log":
                        if not self.log(n, m["instance"], m["entries"]):
                            self.catch_up(n)
                if not self.quiet and time.monotonic() - t_show > 5:
                    t_show = time.monotonic()
                    for n in self.nodes.values():
                        t = n.get("tele", {})
                        s = t.get("safety", {})
                        c = {True: "compatible", False: "REFUSED", None: "versions ?"}[n["compatible"]]
                        print(f"  {n['name']} [{n['slot']}] {'present' if n['present'] else 'ABSENT'} {c} "
                              f"{n['state']} {n.get('causes') or ''} epoch {self.epoch} log n {n['last_n']} "
                              f"PPS {t.get('time', {}).get('pps_err_ppm')} ppm, hb {t.get('hb_age_s')} s, "
                              f"ilk_ok {s.get('ilk_ok')} estop_n {s.get('estop_n')}", flush=True)
        except KeyboardInterrupt:
            pass
        self.evt("stop")
        return 0


# ---------------------------------------------------------------------------------------------------

def one_client(a):
    return Client(zmq.Context.instance(), a.node)


def show(r):
    print(json.dumps(r, indent=1, ensure_ascii=False))
    if r is None:
        return 1
    return 0 if r.get("ok") else 2


def cmd_plan(a):
    p = load_toml(Path(a.folder) / "plan.toml")
    t = p.get("tables", {})
    if "waveforms" in t:
        t["waveforms_b64"] = base64.b64encode((Path(a.folder) / t.pop("waveforms")).read_bytes()).decode()
    if a.unknown_key:
        p["burst"][0]["unknown"] = 1                   # test: refused with UNKNOWN_KEY, before any action
    req = dict(cmd="plan", id=f"{p['plan']['name']}-{int(time.time())}", start_tai=tai() + a.in_s, repeat=a.repeat,
               period_s=a.period, plan=p)
    return show(one_client(a).request(req, 5.0))


SIGNALS = {"M1": 1, "M2": 2, "M3": 3}


def over_budget(segments, budget):
    """Reasons to refuse a stream (empty list: within the budget). Per segment: rate during a window (burst) =
    signals × 4 bytes × fs / decimation; mean rate = burst × window_s / period_s (1 if continuous); each compared with
    the budget of its mode (budget.toml)."""
    fs, reasons = budget["fs_hz"], []
    for i, s in enumerate(segments, 1):
        b = budget["mode"].get(s["mode"], {"mean_mb_s": 0.0, "burst_mb_s": 0.0})
        burst = SIGNALS[s["mode"]] * 4 * fs / s["decim"] / 1e6
        ratio = s["window_s"] / s["period_s"] if "period_s" in s else 1.0
        mean = burst * ratio
        txt = f"segment {i} ({s['mode']} x{s['decim']}, {100 * ratio:.0f} % of the time)"
        if mean > b["mean_mb_s"] * (1 + 1e-6):
            reasons.append(f"{txt}: mean rate {mean:.2f} MB/s > {b['mean_mb_s']:.2f}")
        if burst > b["burst_mb_s"] * (1 + 1e-6):
            reasons.append(f"{txt}: rate in a window {burst:.2f} MB/s > {b['burst_mb_s']:.2f}")
    return reasons


def cmd_stream(a):
    seg = load_toml(a.plan).get("segment")
    if not seg:
        print(f"{a.plan}: no [[segment]]: not a stream plan", file=sys.stderr)
        return 2
    f_budget = Path(a.budget or HERE / "budget.toml")
    reasons = over_budget(seg, load_toml(f_budget))
    if reasons and not a.over_budget:
        print(f"stream refused, over the rate budget of the node ({f_budget}):", file=sys.stderr)
        for m in reasons:
            print(f"  {m}", file=sys.stderr)
        return 2
    for m in reasons:
        print(f"over budget (--over-budget): {m}", file=sys.stderr)
    req = dict(cmd="stream", segments=seg, duration_s=a.duration, pc=a.interface, port=a.port, pattern=int(a.pattern))
    if a.no_stop_on_overflow:
        req["stop_on_overflow"] = 0
    return show(one_client(a).request(req, 5.0))


def cmd_update(a):
    d = Path(a.package).read_bytes()
    sha = hashlib.sha256(d).hexdigest()
    if a.wrong_sha256:
        sha = sha[:-1] + ("0" if sha[-1] != "0" else "1")       # test: one digit changed
    print(f"{a.package}: {len(d)} bytes, sha256 sent {sha}" + (" (wrong)" if a.wrong_sha256 else ""))
    return show(one_client(a).request(dict(cmd="update", sha256=sha, size=len(d)), 120.0, data=d))


def cmd_listen(a):
    ctx = zmq.Context.instance()
    s = ctx.socket(zmq.SUB)
    s.setsockopt(zmq.SUBSCRIBE, b"telemetry")
    host, port = a.node.rsplit(":", 1) if ":" in a.node else (a.node, COMMAND_PORT)
    s.connect(f"tcp://{host}:{int(port) + 1}")
    end = time.monotonic() + a.duration if a.duration else None
    try:
        while end is None or time.monotonic() < end:
            if s.poll(500):
                _, c = s.recv_multipart()
                t = json.loads(c)
                sf = t["safety"]
                w = t.get("wte", {})
                print(f"{time.strftime('%H:%M:%S')} {t['state']:<9} causes {','.join(t['causes']) or '-':<14} "
                      f"hb {t['hb_age_s']} s, forced {sf['forced']}, outputs 0x{sf['outputs']:02X}, "
                      f"COUNTER frozen {t.get('counter_frozen')}, PPS {t.get('time', {}).get('pps_err_ppm')} ppm, "
                      f"WTE acc {w.get('EVT_ACCEPTED')} exe {w.get('EVT_EXECUTED')} flushed {w.get('EVT_FLUSHED')} "
                      f"inv {w.get('invariant')}, log n {t['log_n']}", flush=True)
    except KeyboardInterrupt:
        pass
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--interface", default="192.168.2.1", help="address of the PC on the node network")
    sp = ap.add_subparsers(dest="cmd", required=True)
    sp.add_parser("discover")
    p = sp.add_parser("run")
    p.add_argument("-o", required=True, help="output folder")
    p.add_argument("--node", action="append", help="host (no discovery), can be given several times")
    p.add_argument("--duration", type=float)
    p.add_argument("--epoch", type=int, default=0)
    p.add_argument("--compat", help="compatibility matrix (default: compat.toml next to this script)")
    for name in ("listen", "status", "cancel", "clear", "arm-hpa", "calibrate", "identity"):
        p = sp.add_parser(name)
        p.add_argument("--node", required=True)
        if name == "listen":
            p.add_argument("--duration", type=float)
    p = sp.add_parser("plan")
    p.add_argument("folder")
    p.add_argument("--node", required=True)
    p.add_argument("--in", dest="in_s", type=float, default=0.5, help="start in S seconds")
    p.add_argument("--repeat", type=int, default=1)
    p.add_argument("--period", type=float, default=0.0)
    p.add_argument("--unknown-key", action="store_true", help="test: plan with an unknown key")
    p = sp.add_parser("stream")
    p.add_argument("plan")
    p.add_argument("--node", required=True)
    p.add_argument("--duration", type=float, required=True)
    p.add_argument("--port", type=int, default=4991)
    p.add_argument("--pattern", action="store_true", help="test pattern of rx_bf instead of the ADC samples")
    p.add_argument("--budget", help="rate budget (default: budget.toml next to this script)")
    p.add_argument("--over-budget", action="store_true", help="sent even over the budget (tests)")
    p.add_argument("--no-stop-on-overflow", action="store_true",
                   help="the node goes on with the stream after an overflow (tests)")
    p = sp.add_parser("update")
    p.add_argument("package")
    p.add_argument("--node", required=True)
    p.add_argument("--wrong-sha256", action="store_true")
    p = sp.add_parser("refclk")
    p.add_argument("variant", choices=("xo", "extref"))
    p.add_argument("--node", required=True)
    p = sp.add_parser("role")
    p.add_argument("role", choices=("radar", "cal"))
    p.add_argument("--node", required=True)
    p = sp.add_parser("raw")
    p.add_argument("json")
    p.add_argument("--node", required=True)
    a = ap.parse_args()
    if a.cmd == "discover":
        found = discover(a.interface)
        for d in found:
            print(f"{d['name']} {d['ip']}:{d['port']} {d.get('txt', {})}")
        return 0 if found else 1
    if a.cmd == "run":
        return Controller(a).run()
    if a.cmd == "listen":
        return cmd_listen(a)
    if a.cmd == "plan":
        return cmd_plan(a)
    if a.cmd == "stream":
        return cmd_stream(a)
    if a.cmd == "update":
        return cmd_update(a)
    simple = {"status": "status", "cancel": "cancel", "clear": "clear", "arm-hpa": "arm_hpa", "calibrate": "calibrate",
              "identity": "identity"}
    req = (json.loads(a.json) if a.cmd == "raw" else dict(cmd="refclk", variant=a.variant) if a.cmd == "refclk"
           else dict(cmd="role", role=a.role) if a.cmd == "role" else dict(cmd=simple[a.cmd]))
    return show(one_client(a).request(req, 5.0))


if __name__ == "__main__":
    sys.exit(main())
