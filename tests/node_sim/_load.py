"""Loads the real node module NAME from $NODE_DIR under another name (the simulated one keeps the real name)."""
import importlib.util
import os


def real(name):
    spec = importlib.util.spec_from_file_location("_real_" + name, os.environ["NODE_DIR"] + f"/{name}.py")
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def export(g, m):
    g.update({k: v for k, v in m.__dict__.items() if not k.startswith("__")})
