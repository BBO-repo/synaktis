"""Boot sets and updates of the node, imported by the node service.

Boot sets on the FAT partition (/boot): current/ and previous/, each with system_top.bit, zImage,
zed-fmcomms3-xo.dtb, zed-fmcomms3-extref.dtb and manifest.toml (version, BUILD_HASH, sha256 of the files under
[files]). boot.scr boots the set ${bootset} (current; previous through altbootcmd when bootcount goes over bootlimit
while an update is tried) with the DTB ${refclk}, and passes node.bootset and node.refclk to the kernel.

Update (install): sha256 of the package checked before any write, then content of the package checked against its
manifest, still before any write; files written into new/ and read back; previous/ removed, current/ -> previous/,
new/ -> current/; upgrade_available = 1, bootcount = 0: U-Boot counts the boots of the trial. Confirmation
(confirm), once the node service has finished its initialization: upgrade_available = 0, bootcount = 0. Rollback,
at boot, if the kernel comes from previous/ (node.bootset=previous): current/ -> failed/, previous/ -> current/,
environment reset, failure recorded in the state file.

The U-Boot environment (uboot.env, uboot-redund.env on the FAT partition) is read and written by fw_printenv and
fw_setenv (libubootenv, /etc/fw_env.config). It is never written before boot.scr has initialised it (bootlimit
present): an environment written by Linux without the default variables of U-Boot would prevent the boot.

The dictionary d given to each function is the [deployment] section of the node configuration: boot (FAT
partition), update_state (JSON state file), cmdline (/proc/cmdline), fw_printenv, fw_setenv.
State file: state = none | installed | ok | failed, with tried, active, from (version and bit of the boot sets),
date, confirmed, bytes, bootcount. Error codes (UpdateError.code): ENV, SHA256, PACKAGE, WRITE, SCHEMA.
"""
import hashlib
import io
import json
import os
import shutil
import subprocess
import tarfile
import tempfile
import time
import tomllib
from pathlib import Path

FILES = ("manifest.toml", "system_top.bit", "zImage", "zed-fmcomms3-xo.dtb", "zed-fmcomms3-extref.dtb")
VARIANTS = ("xo", "extref")


class UpdateError(Exception):
    """Refusal of an update or of a setting: protocol code and message."""

    def __init__(self, code, message):
        super().__init__(message)
        self.code = code


def sha256(data):
    return hashlib.sha256(data).hexdigest()


class Env:
    """U-Boot environment through fw_printenv / fw_setenv."""

    def __init__(self, d):
        self.printenv, self.setenv = d["fw_printenv"], d["fw_setenv"]

    def read(self):
        r = subprocess.run(self.printenv.split(), capture_output=True, text=True, timeout=10)
        if r.returncode:
            raise UpdateError("ENV", f"fw_printenv: {r.stderr.strip() or r.returncode}")
        return dict(line.split("=", 1) for line in r.stdout.splitlines() if "=" in line)

    def check_initialised(self):
        """Raises UpdateError if boot.scr has not initialised the environment yet."""
        e = self.read()
        if "bootlimit" not in e or "altbootcmd" not in e:
            raise UpdateError("ENV", "U-Boot environment not initialised by boot.scr (bootlimit, altbootcmd missing)")
        return e

    def write(self, **kv):
        """All the variables in one write (fw_setenv --script, lines key=value), then read back: fw_setenv
        ignores a line without "=" without an error."""
        with tempfile.NamedTemporaryFile("w", suffix=".env", delete=False) as f:
            f.write("".join(f"{k}={v}\n" for k, v in kv.items()))
        try:
            r = subprocess.run(self.setenv.split() + ["--script", f.name], capture_output=True, text=True, timeout=10)
        finally:
            os.unlink(f.name)
        if r.returncode:
            raise UpdateError("ENV", f"fw_setenv: {r.stderr.strip() or r.returncode}")
        os.sync()
        e = self.read()
        diff = {k: e.get(k) for k, v in kv.items() if e.get(k) != str(v)}
        if diff:
            raise UpdateError("ENV", f"fw_setenv without effect, read back: {diff}")


def kernel_args(d):
    """node.* parameters of the kernel command line (set by boot.scr)."""
    try:
        words = Path(d["cmdline"]).read_text().split()
    except OSError:
        words = []
    return dict(w.split("=", 1) for w in words if w.startswith("node.") and "=" in w)


def manifest(folder):
    try:
        return tomllib.loads((Path(folder) / "manifest.toml").read_text())
    except (OSError, tomllib.TOMLDecodeError):
        return {}


def read_state(d):
    try:
        return json.loads(Path(d["update_state"]).read_text())
    except (OSError, ValueError):
        return {"state": "none"}


def write_state(d, state):
    p = Path(d["update_state"])
    p.parent.mkdir(parents=True, exist_ok=True)
    tmp = p.with_suffix(".tmp")
    tmp.write_text(json.dumps(state, indent=1, ensure_ascii=False))
    tmp.replace(p)
    return state


def now():
    return time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())


def summary(m):
    return dict(version=m.get("version"), bit=m.get("bit"))


def at_boot(d):
    """Boot state; does the rollback if the kernel comes from previous/. Returns dict(bootset, refclk, trial,
    bootcount, update, message)."""
    boot = Path(d["boot"])
    k = kernel_args(d)
    bootset, refclk = k.get("node.bootset", "current"), k.get("node.refclk", "xo")
    state = read_state(d)
    env = Env(d)
    try:
        e = env.read()
    except UpdateError as x:
        return dict(bootset=bootset, refclk=refclk, trial=False, bootcount=None, update=state, message=str(x))
    message = ""
    trial = False
    if bootset == "previous":
        cur, prev = boot / "current", boot / "previous"
        if cur.exists():
            # failed trial: the set tried goes to failed/, the set that booted becomes current/ again
            tried = summary(manifest(cur))
            shutil.rmtree(boot / "failed", ignore_errors=True)
            cur.rename(boot / "failed")
            prev.rename(cur)
            os.sync()
            if "bootlimit" in e:
                env.write(upgrade_available=0, bootcount=0)
            state = write_state(d, dict(state="failed", tried=tried, active=summary(manifest(cur)), date=now(),
                                        bootcount=e.get("bootcount")))
            message = f"rollback: {tried['version']} ({tried['bit']}) failed, previous boot set restored"
        else:
            prev.rename(cur)                      # power cut during the swap: only previous/ was left
            os.sync()
            message = "current/ missing: previous/ renamed current/"
    elif e.get("upgrade_available") == "1":
        trial = True
        message = f"trial of an update, boot {e.get('bootcount')} of {e.get('bootlimit')}"
    return dict(bootset=bootset, refclk=refclk, trial=trial, bootcount=e.get("bootcount"), update=state,
                message=message)


def confirm(d):
    """Trial boot successful: U-Boot stops counting, the current set is kept."""
    Env(d).write(upgrade_available=0, bootcount=0)
    state = read_state(d)
    state.update(state="ok", active=summary(manifest(Path(d["boot"]) / "current")), confirmed=now())
    return write_state(d, state)


def check_package(data, sha_expected):
    """Checks without any write: sha256 of the package, members, manifest; returns (manifest, {name: bytes})."""
    sha = sha256(data)
    if sha != sha_expected.lower():
        raise UpdateError("SHA256", f"sha256 of the package {sha}, expected {sha_expected}")
    try:
        with tarfile.open(fileobj=io.BytesIO(data), mode="r:") as t:
            content = {}
            for m in t.getmembers():
                if not m.isfile() or m.name not in FILES or m.name in content:
                    raise UpdateError("PACKAGE", f"unexpected member: {m.name}")
                content[m.name] = t.extractfile(m).read()
    except tarfile.TarError as x:
        raise UpdateError("PACKAGE", f"unreadable tar: {x}") from None
    missing = [f for f in FILES if f not in content]
    if missing:
        raise UpdateError("PACKAGE", f"missing files: {', '.join(missing)}")
    try:
        m = tomllib.loads(content["manifest.toml"].decode())
    except (UnicodeDecodeError, tomllib.TOMLDecodeError) as x:
        raise UpdateError("PACKAGE", f"unreadable manifest: {x}") from None
    for f in FILES[1:]:
        if m.get("files", {}).get(f) != sha256(content[f]):
            raise UpdateError("PACKAGE", f"{f}: sha256 differs from the manifest")
    return m, content


def install(d, data, sha_expected):
    """Installs a package as the new current boot set; returns the update state."""
    m, content = check_package(data, sha_expected)
    env = Env(d)
    env.check_initialised()
    boot = Path(d["boot"])
    new = boot / "new"
    shutil.rmtree(new, ignore_errors=True)
    new.mkdir()
    for f, b in content.items():
        with open(new / f, "wb") as out:
            out.write(b)
            out.flush()
            os.fsync(out.fileno())
    os.sync()
    for f, b in content.items():                 # read back (SD card)
        if sha256((new / f).read_bytes()) != sha256(b):
            shutil.rmtree(new, ignore_errors=True)
            raise UpdateError("WRITE", f"{f} read back differs from what was written")
    previous = summary(manifest(boot / "current"))
    shutil.rmtree(boot / "previous", ignore_errors=True)
    if (boot / "current").exists():
        (boot / "current").rename(boot / "previous")
    new.rename(boot / "current")
    os.sync()
    env.write(upgrade_available=1, bootcount=0)
    return write_state(d, {"state": "installed", "tried": summary(m), "from": previous, "date": now(),
                           "bytes": len(data)})


def set_refclk(d, variant):
    if variant not in VARIANTS:
        raise UpdateError("SCHEMA", f"unknown variant {variant}")
    env = Env(d)
    env.check_initialised()
    env.write(refclk=variant)
    return variant
