#!/usr/bin/env python3
"""AD9361 settings and loopback capture.

Usage: ad9361_config.py PARAMS.toml [--check | --set] [-o FOLDER]

  --check     validates PARAMS.toml and stops (no radio access, no libiio needed: also usable on the PC)
  --set       applies the settings, prints the values read back from the driver and stops
  no option   validates PARAMS.toml and the TX file, applies the settings, sends tx.file in a loop on TX1/TX2
              (cyclic DMA), captures RX1 + RX2 into FOLDER/rx.iq, stops the emission, writes FOLDER/status.toml
              (end-to-end test of the radio chain, TX cabled to RX). The TX file is looked for next to PARAMS.toml.

PARAMS.toml: [radio] lo_rx_hz, lo_tx_hz, fs_hz, rf_bandwidth_hz, rx_port, tx_port; [rx] gain_mode, gain_db,
n_samples; [tx] atten_db, file (int16 I1 Q1 I2 Q2). The node service uses apply_params.
Exit codes: 0 OK, 2 invalid params.toml or TX file (radio untouched), 3 radio error.
"""
import argparse
import hashlib
import sys
import time
import tomllib
from datetime import datetime, timezone
from pathlib import Path

N_CHANNELS = 4               # I1 Q1 I2 Q2
SAMPLE_BYTES = 2 * N_CHANNELS
TX_MUTE_DB = 89.75           # maximum attenuation, applied at the end of a run
SETTLE_S = 0.2               # wait between the start of the emission and the capture


class SchemaError(Exception):
    pass


def _num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool)


def _int_in(lo, hi):
    return lambda v: isinstance(v, int) and not isinstance(v, bool) and lo <= v <= hi


def _pair_in(lo, hi, step=None):
    def check(v):
        return (isinstance(v, list) and len(v) == 2
                and all(_num(x) and lo <= x <= hi for x in v)
                and (step is None or all(float(x / step).is_integer() for x in v)))
    return check


def _one_of(*choices):
    return lambda v: v in choices


# Schema of params.toml: section -> key -> (check, description of the range)
SCHEMA = {
    "radio": {
        "lo_rx_hz":        (_int_in(70_000_000, 6_000_000_000), "integer, 70 MHz to 6 GHz"),
        "lo_tx_hz":        (_int_in(70_000_000, 6_000_000_000), "integer, 70 MHz to 6 GHz"),
        "fs_hz":           (_int_in(2_083_334, 61_440_000), "integer, 2 083 334 to 61 440 000"),
        "rf_bandwidth_hz": (_int_in(200_000, 56_000_000), "integer, 200 kHz to 56 MHz"),
        "rx_port":         (_one_of("A_BALANCED"), '"A_BALANCED"'),
        "tx_port":         (_one_of("A"), '"A"'),
    },
    "rx": {
        "gain_mode": (_one_of("manual"), '"manual"'),
        "gain_db":   (_pair_in(-3, 71), "2 values, -3 to 71 dB"),
        "n_samples": (_int_in(1_024, 16_777_216), "integer, 1 024 to 16 777 216"),
    },
    "tx": {
        "atten_db": (_pair_in(0, 89.75, 0.25), "2 values, 0 to 89.75 dB, step 0.25"),
        "file":     (lambda v: isinstance(v, str) and v.endswith(".iq"), "file name .iq"),
    },
}


def load_params(path):
    """Reads params.toml and validates all of it; raises SchemaError at the first error."""
    with open(path, "rb") as f:
        params = tomllib.load(f)
    for section in params:
        if section not in SCHEMA:
            raise SchemaError(f"unknown section: [{section}]")
    for section, keys in SCHEMA.items():
        if section not in params:
            raise SchemaError(f"missing section: [{section}]")
        for key in params[section]:
            if key not in keys:
                raise SchemaError(f"unknown key: {section}.{key}")
        for key, (check, rng) in keys.items():
            if key not in params[section]:
                raise SchemaError(f"missing key: {section}.{key}")
            value = params[section][key]
            if not check(value):
                raise SchemaError(f"invalid value: {section}.{key} = {value!r} (expected: {rng})")
    return params


def load_tx(path):
    """Reads the TX file; raises SchemaError if it is missing, empty or of a wrong size."""
    if not path.is_file():
        raise SchemaError(f"TX file not found: {path}")
    data = path.read_bytes()
    if not data or len(data) % SAMPLE_BYTES:
        raise SchemaError(f"invalid TX file: {path} ({len(data)} bytes, "
                          f"non-zero multiple of {SAMPLE_BYTES} expected)")
    return data


def _phy_attr(phy, channel, output, attr):
    return phy.find_channel(channel, output).attrs[attr]


def apply_params(ctx, params):
    """Applies params to ad9361-phy, then reads every value back from the driver."""
    phy = ctx.find_device("ad9361-phy")
    radio, rx, tx = params["radio"], params["rx"], params["tx"]

    def put(channel, output, attr, value):
        _phy_attr(phy, channel, output, attr).value = str(value)

    # order: fs, then bandwidth, then LO, ports, gains
    put("voltage0", False, "sampling_frequency", radio["fs_hz"])
    put("voltage0", False, "rf_bandwidth", radio["rf_bandwidth_hz"])
    put("voltage0", True, "rf_bandwidth", radio["rf_bandwidth_hz"])
    put("altvoltage0", True, "frequency", radio["lo_rx_hz"])
    put("altvoltage1", True, "frequency", radio["lo_tx_hz"])
    put("voltage0", False, "rf_port_select", radio["rx_port"])
    put("voltage0", True, "rf_port_select", radio["tx_port"])
    for i in (0, 1):
        put(f"voltage{i}", False, "gain_control_mode", rx["gain_mode"])
        put(f"voltage{i}", False, "hardwaregain", rx["gain_db"][i])
        put(f"voltage{i}", True, "hardwaregain", -tx["atten_db"][i])

    def get(channel, output, attr):
        return _phy_attr(phy, channel, output, attr).value

    def db(text):                                # "-30.000000 dB" -> -30.0
        return float(text.split()[0])

    return {
        "radio": {
            "lo_rx_hz": int(get("altvoltage0", True, "frequency")),
            "lo_tx_hz": int(get("altvoltage1", True, "frequency")),
            "fs_hz": int(get("voltage0", False, "sampling_frequency")),
            "rf_bandwidth_hz": int(get("voltage0", False, "rf_bandwidth")),
            "rx_port": get("voltage0", False, "rf_port_select"),
            "tx_port": get("voltage0", True, "rf_port_select"),
        },
        "rx": {
            "gain_mode": get("voltage0", False, "gain_control_mode"),
            "gain_db": [db(get(f"voltage{i}", False, "hardwaregain")) for i in (0, 1)],
        },
        "tx": {
            "atten_db": [-db(get(f"voltage{i}", True, "hardwaregain")) for i in (0, 1)],
        },
    }


def mute_tx(ctx):
    """Maximum TX attenuation on both channels (end of a run, also on error)."""
    phy = ctx.find_device("ad9361-phy")
    for i in (0, 1):
        _phy_attr(phy, f"voltage{i}", True, "hardwaregain").value = str(-TX_MUTE_DB)


def _enable_all(dev, output):
    for i in range(N_CHANNELS):
        dev.find_channel(f"voltage{i}", output).enabled = True


def transmit_and_capture(ctx, tx_data, n_samples):
    """Sends tx_data in a loop (cyclic DMA), captures n_samples on RX1 + RX2, stops the emission."""
    import iio

    txdev = ctx.find_device("cf-ad9361-dds-core-lpc")
    rxdev = ctx.find_device("cf-ad9361-lpc")
    _enable_all(txdev, True)
    _enable_all(rxdev, False)

    txbuf = iio.Buffer(txdev, len(tx_data) // SAMPLE_BYTES, True)
    try:
        txbuf.write(bytearray(tx_data))
        txbuf.push()
        time.sleep(SETTLE_S)
        rxbuf = iio.Buffer(rxdev, n_samples, False)
        try:
            rxbuf.refill()                       # first buffer dropped (transients)
            rxbuf.refill()
            return bytes(rxbuf.read())
        finally:
            del rxbuf
    finally:
        del txbuf                                # releases the cyclic DMA: end of the emission


def _toml_value(v):
    if isinstance(v, str):
        return '"' + v.replace("\\", "\\\\").replace('"', '\\"') + '"'
    if isinstance(v, bool):
        return "true" if v else "false"                  # TOML: true / false
    if isinstance(v, list):
        return "[" + ", ".join(_toml_value(x) for x in v) + "]"
    return repr(v)


def write_toml(path, data):
    """Writes a dictionary {section: {key: value}} as TOML (simple types only)."""
    lines = []
    for section, values in data.items():
        lines.append(f"[{section}]")
        lines += [f"{key} = {_toml_value(value)}" for key, value in values.items()]
        lines.append("")
    Path(path).write_text("\n".join(lines), encoding="utf-8")


def main():
    ap = argparse.ArgumentParser(description="AD9361 settings and loopback capture")
    ap.add_argument("params", type=Path)
    ap.add_argument("--check", action="store_true", help="validates params.toml and stops")
    ap.add_argument("--set", action="store_true", help="applies the settings, prints the values read back and stops")
    ap.add_argument("-o", "--outdir", type=Path, default=Path("."))
    args = ap.parse_args()

    # 1. full validation before any action on the radio
    try:
        params = load_params(args.params)
        tx_path = args.params.parent / params["tx"]["file"]
        tx_data = None if (args.check or args.set) else load_tx(tx_path)
    except (SchemaError, tomllib.TOMLDecodeError, OSError) as e:
        print(f"ad9361_config: {args.params}: {e}", file=sys.stderr)
        return 2
    if args.check:
        print(f"ad9361_config: {args.params}: OK")
        return 0

    import iio                                   # imported here: --check works without libiio
    ctx = iio.LocalContext()

    # 2. settings, 3. emission + capture, 4. status.toml
    try:
        applied = apply_params(ctx, params)
        if args.set:
            for section, values in applied.items():
                for key, value in values.items():
                    print(f"{section}.{key} = {value}")
            return 0

        n_samples = params["rx"]["n_samples"]
        utc = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%fZ")
        rx_data = transmit_and_capture(ctx, tx_data, n_samples)
    except (OSError, KeyError, ValueError) as e:
        print(f"ad9361_config: radio error: {e}", file=sys.stderr)
        return 3
    finally:
        if not args.set:
            mute_tx(ctx)

    args.outdir.mkdir(parents=True, exist_ok=True)
    rx_path = args.outdir / "rx.iq"
    rx_path.write_bytes(rx_data)

    applied["rx"]["n_samples"] = n_samples
    applied["tx"]["file"] = params["tx"]["file"]
    applied["tx"]["n_samples"] = len(tx_data) // SAMPLE_BYTES
    applied["tx"]["sha256"] = hashlib.sha256(tx_data).hexdigest()
    status = dict(applied)
    status["capture"] = {
        "utc": utc,
        "n_samples": len(rx_data) // SAMPLE_BYTES,
        "size_bytes": len(rx_data),
        "sha256": hashlib.sha256(rx_data).hexdigest(),
    }
    write_toml(args.outdir / "status.toml", status)
    print(f"ad9361_config: {rx_path}: {status['capture']['n_samples']} samples, "
          f"{len(rx_data)} bytes; {args.outdir / 'status.toml'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
