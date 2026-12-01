#!/usr/bin/env python3
"""Local web UI for the ADAU1466 Ultranet mixer.

Talks to a running dsp/tools/tcpi_server.py (SigmaStudio TCPIP protocol,
ADAU146x variant) and serves a small HTML mixer on http://127.0.0.1:8080.

    python3 web/server.py                      # DSP at 127.0.0.1:8086
    python3 web/server.py --dsp 127.0.0.1:18086 --port 8081
    python3 web/server.py --fpga /dev/ttyACM2  # Mojo FPGA mixer instead of the DSP

Standard library only. Parameter addresses come from SigmaStudio's
ParamAddress.dat; which names belong to which UI control is configured in
mapping.json next to this file (patterns, never fixed addresses). With
--fpga the same UI drives the FPGA build through fpga_client.py, using
fpga_params.dat and mapping_fpga.json by default (fpga/PROTOCOL.md).
"""
from __future__ import annotations

import argparse
import fnmatch
import json
import math
import os
import socket
import struct
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
from fpga_client import DspError, FpgaClient, comp_levels, tau_to_coef  # noqa: E402

DEFAULT_PARAMS = os.path.join(HERE, "..", "dsp", "sigmastudio", "ultranet_mixer_IC 1", "ParamAddress.dat")
DEFAULT_MAPPING = os.path.join(HERE, "mapping.json")
DEFAULT_STATE = os.path.join(HERE, "state.json")
FPGA_PARAMS = os.path.join(HERE, "fpga_params.dat")
FPGA_MAPPING = os.path.join(HERE, "mapping_fpga.json")
FPGA_STATE = os.path.join(HERE, "state_fpga.json")
STATIC_DIR = os.path.join(HERE, "static")

CTRL_WRITE = 0x09
CTRL_READ_REQ = 0x0A
CTRL_READ_RESP = 0x0B
CHIP = 0x01
REG_BASE = 0xF000          # addresses from here on are 16-bit registers
NEG_INF_DB = -90.0         # fader values at/below this mean "off" (gain 0)


# --------------------------------------------------------------------------- numerics

def to_fixed(x: float) -> int:
    """8.24 two's complement, clamped to the 32-bit range, as an unsigned int."""
    v = int(round(x * (1 << 24)))
    v = max(-(1 << 31), min((1 << 31) - 1, v))
    return v & 0xFFFFFFFF


def from_fixed(word: int) -> float:
    word &= 0xFFFFFFFF
    if word & 0x80000000:
        word -= 1 << 32
    return word / (1 << 24)


def pack_words(values) -> bytes:
    return b"".join(struct.pack(">I", to_fixed(v)) for v in values)


def unpack_words(data: bytes):
    return [from_fixed(w) for (w,) in struct.iter_unpack(">I", data)]


def db_to_lin(db) -> float:
    if db is None or db <= NEG_INF_DB:
        return 0.0
    return 10.0 ** (db / 20.0)


def lin_to_db(lin: float) -> float:
    if lin <= 0:
        return NEG_INF_DB
    return 20.0 * math.log10(lin)


def pan_gains(level_db, pan: float, mute: bool = False):
    """Constant-power pan law. pan -1 = hard left, 0 = centre (-3 dB each), +1 = hard right."""
    if mute:
        return 0.0, 0.0
    g = db_to_lin(level_db)
    p = max(-1.0, min(1.0, float(pan)))
    theta = (p + 1.0) * math.pi / 4.0
    return g * math.cos(theta), g * math.sin(theta)


def biquad(kind: str, freq: float, gain_db: float, q: float, fs: float = 48000.0) -> dict:
    """RBJ cookbook biquad in ADI convention: y = B0 x + B1 x1 + B2 x2 + A1 y1 + A2 y2
    (A1/A2 are the negated, a0-normalised textbook a1/a2).

    A gain of exactly 0 dB returns the identity filter (B0 = 1, rest 0): the RBJ
    formulas then give pole/zero pairs that cancel, which is the same transfer
    function but not the same coefficients.
    """
    fs = float(fs)
    freq = min(max(float(freq), 1.0), fs / 2.0 - 1.0)
    q = min(max(float(q), 0.05), 50.0)
    gain_db = min(max(float(gain_db), -30.0), 30.0)
    if abs(gain_db) < 1e-9:
        return {"B0": 1.0, "B1": 0.0, "B2": 0.0, "A1": 0.0, "A2": 0.0}
    A = 10.0 ** (gain_db / 40.0)
    w0 = 2.0 * math.pi * freq / fs
    cw, sw = math.cos(w0), math.sin(w0)
    alpha = sw / (2.0 * q)
    if kind == "peaking":
        b0, b1, b2 = 1 + alpha * A, -2 * cw, 1 - alpha * A
        a0, a1, a2 = 1 + alpha / A, -2 * cw, 1 - alpha / A
    elif kind == "lowshelf":
        sa = 2 * math.sqrt(A) * alpha
        b0 = A * ((A + 1) - (A - 1) * cw + sa)
        b1 = 2 * A * ((A - 1) - (A + 1) * cw)
        b2 = A * ((A + 1) - (A - 1) * cw - sa)
        a0 = (A + 1) + (A - 1) * cw + sa
        a1 = -2 * ((A - 1) + (A + 1) * cw)
        a2 = (A + 1) + (A - 1) * cw - sa
    elif kind == "highshelf":
        sa = 2 * math.sqrt(A) * alpha
        b0 = A * ((A + 1) + (A - 1) * cw + sa)
        b1 = -2 * A * ((A - 1) + (A + 1) * cw)
        b2 = A * ((A + 1) + (A - 1) * cw - sa)
        a0 = (A + 1) - (A - 1) * cw + sa
        a1 = 2 * ((A - 1) - (A + 1) * cw)
        a2 = (A + 1) - (A - 1) * cw - sa
    else:
        raise ValueError(f"unknown filter type {kind!r}")
    return {"B0": b0 / a0, "B1": b1 / a0, "B2": b2 / a0, "A1": -a1 / a0, "A2": -a2 / a0}


def ms_to_db(ms: float, floor_db: float = -100.0) -> float:
    if ms <= 0:
        return floor_db
    return max(floor_db, 10.0 * math.log10(ms))


def peak_to_db(peak: float, floor_db: float = -100.0) -> float:
    """Linear peak (1.0 = 0 dBFS) to dB, for meters with format "peak"."""
    if peak <= 0:
        return floor_db
    return max(floor_db, 20.0 * math.log10(peak))


def comp_curve(threshold_db: float, ratio, knee_db: float = 0.0, makeup_db: float = 0.0,
               count: int = 54, start_db: float = -133.0, step_db: float = 3.0,
               default_gain: float = 1.0, default_last: float = 0.70710678, levels=None) -> dict:
    """Gain table for the SigmaStudio RMS compressor: entry k is the linear gain at
    detector level L_k = start_db + k*step_db, or L_k = levels[k] when an explicit
    list of levels is given (the FPGA's non-uniform buckets; count is then len(levels)).
    Soft knee of width W around T:

        g(L) = 0                                   L <= T - W/2
        g(L) = -(1 - 1/R) (L - T + W/2)^2 / (2 W)  T - W/2 < L < T + W/2
        g(L) = -(1 - 1/R) (L - T)                  L >= T + W/2

    The pre-make-up curve is clamped to [0, 1] and to SigmaStudio's default table
    (1.0 everywhere, 0.7071 for the last entry); make-up is applied after that and
    may exceed 1.0 (up to the 8.24 range). Returns {"gains": [...], "gain_db": [...], "levels": [...]}.
    """
    if ratio in ("inf", "Inf", "INF", None) or (isinstance(ratio, (int, float)) and (ratio == float("inf") or ratio >= 1000)):
        slope = 1.0
    else:
        r = float(ratio)
        if r < 1.0:
            raise ValueError("ratio must be >= 1")
        slope = 1.0 - 1.0 / r
    T, W = float(threshold_db), max(0.0, float(knee_db))
    mk = 10.0 ** (float(makeup_db) / 20.0)
    if levels is not None:
        levels = [float(v) for v in levels]
        count = len(levels)
    gains, gdb, out_levels = [], [], []
    for k in range(count):
        L = levels[k] if levels is not None else start_db + k * step_db
        if L <= T - W / 2:
            g = 0.0
        elif W > 0 and L < T + W / 2:
            g = -slope * (L - T + W / 2) ** 2 / (2 * W)
        else:
            g = -slope * (L - T)
        lin = min(max(10.0 ** (g / 20.0), 0.0), 1.0)
        lin = min(lin, default_last if k == count - 1 else default_gain)
        lin = min(lin * mk, 127.99999994)
        gains.append(lin)
        gdb.append(g)
        out_levels.append(L)
    return {"gains": gains, "gain_db": gdb, "levels": out_levels}


# --------------------------------------------------------------------------- DSP link
# DspError lives in fpga_client.py (shared by both back ends) and is re-exported here.

class TcpiClient:
    """One TCP connection to tcpi_server.py; thread safe, reconnects on demand."""

    def __init__(self, host: str, port: int, timeout: float = 2.0):
        self.host, self.port, self.timeout = host, port, timeout
        self.sock = None
        self.lock = threading.RLock()
        self.last_error = None
        self._last_safeload = 0.0

    @property
    def connected(self) -> bool:
        return self.sock is not None

    def _connect(self):
        if self.sock is None:
            try:
                self.sock = socket.create_connection((self.host, self.port), timeout=self.timeout)
                self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self.last_error = None
            except OSError as exc:
                self.sock = None
                self.last_error = str(exc)
                raise DspError(f"DSP server {self.host}:{self.port} unreachable: {exc}") from exc

    def close(self):
        with self.lock:
            if self.sock:
                try:
                    self.sock.close()
                finally:
                    self.sock = None

    def _drop(self, exc):
        self.last_error = str(exc)
        self.close()

    def _recv_exact(self, n: int) -> bytes:
        out = b""
        while len(out) < n:
            chunk = self.sock.recv(n - len(out))
            if not chunk:
                raise OSError("connection closed by DSP server")
            out += chunk
        return out

    def write(self, addr: int, data: bytes, safeload_flag: int = 0) -> None:
        frame = struct.pack(">BBBIBIH", CTRL_WRITE, safeload_flag, 0, 14 + len(data), CHIP, len(data), addr) + data
        with self.lock:
            self._connect()
            try:
                self.sock.sendall(frame)
            except OSError as exc:
                self._drop(exc)
                raise DspError(f"write 0x{addr:04X} failed: {exc}") from exc

    def read(self, addr: int, nbytes: int) -> bytes:
        req = struct.pack(">BIBIHH", CTRL_READ_REQ, 14, CHIP, nbytes, addr, 0)
        with self.lock:
            self._connect()
            try:
                self.sock.sendall(req)
                hdr = self._recv_exact(14)
                kind, total, _chip, dlen, raddr, ok, _ = struct.unpack(">BIBIHBB", hdr)
                if kind != CTRL_READ_RESP:
                    raise OSError(f"unexpected response type 0x{kind:02X}")
                data = self._recv_exact(dlen)
            except OSError as exc:
                self._drop(exc)
                raise DspError(f"read 0x{addr:04X} failed: {exc}") from exc
        if not ok:
            raise DspError(f"DSP server reported read error at 0x{addr:04X}")
        return data

    # word / register helpers
    def write_words(self, addr: int, values) -> None:
        self.write(addr, pack_words(values))

    def read_words(self, addr: int, n: int = 1):
        return unpack_words(self.read(addr, 4 * n))

    def read_reg(self, addr: int) -> int:
        return struct.unpack(">H", self.read(addr, 2))[0]

    def safeload(self, sl: dict, target_addr: int, values) -> None:
        """Atomic write of 1..5 words via the ADAU146x software safeload."""
        values = list(values)
        if not 1 <= len(values) <= 5:
            raise ValueError("safeload takes 1..5 words")
        with self.lock:
            wait = sl.get("settle_s", 0.0015) - (time.monotonic() - self._last_safeload)
            if wait > 0:
                time.sleep(wait)
            self.write_words(sl["data"], values)
            self.write(sl["address"], struct.pack(">I", target_addr))
            self.write(sl["num_lower"], struct.pack(">I", len(values)))   # triggers the transfer
            self._last_safeload = time.monotonic()


# --------------------------------------------------------------------------- parameter map

class ParamMap:
    def __init__(self, path: str):
        self.path = path
        self.names: dict[str, int] = {}
        self.mtime = None
        self.error = None

    def load(self) -> None:
        names = {}
        try:
            with open(self.path, "r", encoding="utf-8", errors="replace") as fh:
                for line in fh:
                    line = line.strip()
                    if not line or line.startswith("#"):
                        continue
                    parts = line.split("\t") if "\t" in line else line.split()
                    if len(parts) < 2:
                        continue
                    try:
                        names[parts[0].strip()] = int(parts[1].strip(), 0)
                    except ValueError:
                        continue
            self.mtime = os.path.getmtime(self.path)
            self.error = None
        except OSError as exc:
            self.error = str(exc)
        self.names = names

    def match(self, pattern: str, **fmt) -> list[str]:
        """Names matching the pattern after str.format substitution, sorted by address."""
        try:
            pat = pattern.format(**fmt) if fmt else pattern
        except (KeyError, IndexError, ValueError):
            pat = pattern
        hits = [n for n in self.names if fnmatch.fnmatchcase(n, pat)]
        return sorted(hits, key=lambda n: self.names[n])

    def first(self, pattern: str, **fmt):
        hits = self.match(pattern, **fmt)
        return hits[0] if hits else None


# --------------------------------------------------------------------------- mixer core

class Mixer:
    def __init__(self, dsp: TcpiClient, params: ParamMap, mapping: dict, state_path=None):
        self.dsp = dsp
        self.params = params
        self.mapping = mapping
        self.state_path = state_path
        self.lock = threading.RLock()
        self.fs = float(mapping.get("fs", 48000))
        self.nch = int(mapping.get("channels", 16))
        self.values: dict[str, float] = {}      # last linear value written per parameter name
        self.state = self._default_state()
        self._load_state()
        self.params.load()

    # -- state ---------------------------------------------------------------
    def _default_state(self) -> dict:
        ch = []
        ig = self.mapping["controls"].get("input_gain", {})
        for i in range(self.nch):
            ch.append({"name": f"Ch {i + 1}", "input_gain": ig.get("default", 0), "level_db": 0.0, "pan": 0.0, "mute": False})
        eq = {}
        for band, cfg in self.mapping.get("eq", {}).get("bands", {}).items():
            eq[str(band)] = dict(cfg.get("default", {"type": "peaking", "freq": 1000, "gain_db": 0, "q": 1.0}))
        master = {}
        for name, cfg in self.mapping["controls"].items():
            if cfg.get("section") != "channel":
                master[name] = cfg.get("default", 0)
        cp = self.mapping.get("compressor", {})
        comp = {k: cp.get(k, {}).get("default", 0) for k in ("threshold", "ratio", "knee", "makeup")}
        return {"channels": ch, "eq": eq, "master": master, "comp": comp, "links": [False] * (self.nch // 2)}

    def _load_state(self):
        if not self.state_path or not os.path.exists(self.state_path):
            return
        try:
            with open(self.state_path, "r", encoding="utf-8") as fh:
                saved = json.load(fh)
        except (OSError, ValueError) as exc:
            print(f"warning: ignoring state file {self.state_path}: {exc}", file=sys.stderr)
            return
        for i, ch in enumerate(saved.get("channels", [])[: self.nch]):
            self.state["channels"][i].update({k: ch[k] for k in ("name", "input_gain", "level_db", "pan", "mute") if k in ch})
        for band, cfg in saved.get("eq", {}).items():
            if band in self.state["eq"]:
                self.state["eq"][band].update(cfg)
        for k, v in saved.get("master", {}).items():
            if k in self.state["master"]:
                self.state["master"][k] = v
        for k, v in saved.get("comp", {}).items():
            if k in self.state["comp"]:
                self.state["comp"][k] = v
        links = saved.get("links") or []
        for i in range(min(len(links), len(self.state["links"]))):
            self.state["links"][i] = bool(links[i])
        for pair, on in enumerate(self.state["links"]):
            if on:
                self._enforce_link(pair, 2 * pair)

    def _save_state(self):
        if not self.state_path:
            return
        tmp = self.state_path + ".tmp"
        try:
            with open(tmp, "w", encoding="utf-8") as fh:
                json.dump(self.state, fh, indent=1)
            os.replace(tmp, self.state_path)
        except OSError as exc:
            print(f"warning: cannot save state: {exc}", file=sys.stderr)

    # -- resolution ----------------------------------------------------------
    def resolve_control(self, name: str, channel=None):
        cfg = self.mapping["controls"].get(name)
        if cfg is None:
            return None
        fmt = {"ch": int(channel)} if channel is not None else {}
        return self.params.first(cfg["pattern"], **fmt)

    def resolve_mixer(self, channel: int):
        mx = self.mapping["mixer"]
        return self.params.first(mx["left"], ch=channel), self.params.first(mx["right"], ch=channel)

    def resolve_eq(self, band) -> dict:
        eq = self.mapping["eq"]
        out = {}
        for coef in eq["coefs"]:
            out[coef] = self.params.first(eq["pattern"], coef=coef, band=band)
        return out

    def resolve_safeload(self):
        sl = self.mapping.get("safeload") or {}      # absent for back ends without one (FPGA)
        out = {}
        for key in ("data", "address", "num_lower", "num_upper"):
            name = sl.get(key)
            addr = self.params.names.get(name) if name else None
            out[key] = addr
        out["settle_s"] = float(sl.get("settle_ms", 1.5)) / 1000.0
        return out

    def channel_meter_names(self) -> list:
        """Per-channel detector names from the explicit list in mapping.json; None where
        the name is not in ParamAddress.dat (that strip's meter stays empty)."""
        names = list(self.mapping["meters"].get("channels") or [])[: self.nch]
        names += [None] * (self.nch - len(names))
        return [n if n and n in self.params.names else None for n in names]

    def meter_names(self) -> list[str]:
        """Master-section meters: every *.rms that is not a channel detector."""
        chans = set(n for n in self.channel_meter_names() if n)
        return [n for n in self.params.match(self.mapping["meters"]["pattern"]) if n not in chans]

    def meter_label(self, name: str) -> str:
        for pat, label in self.mapping["meters"].get("labels", {}).items():
            if fnmatch.fnmatchcase(name, pat):
                return label
        return name.split(".")[0]

    def meter_list(self) -> list[dict]:
        return [{"name": n, "label": self.meter_label(n), "addr": self.params.names[n]} for n in self.meter_names()]

    def resolve_gr(self):
        """pre/post form of meters.gain_reduction: the two level meters whose dB difference is shown."""
        gr = self.mapping["meters"].get("gain_reduction") or {}
        pre, post = self.params.first(gr.get("pre", "")), self.params.first(gr.get("post", ""))
        return (pre, post) if pre and post and pre != post else (None, None)

    def resolve_gr_gain(self):
        """gain form of meters.gain_reduction: a meter holding the applied linear gain
        (gr_db = 20 log10(gain) - makeup_db), used by the FPGA back end."""
        gr = self.mapping["meters"].get("gain_reduction") or {}
        return self.params.first(gr["gain"]) if gr.get("gain") else None

    def comp_levels_list(self):
        """Explicit detector levels for the compressor table, or None for the start/step grid."""
        cp = self.mapping.get("compressor") or {}
        lv = cp.get("levels")
        if lv == "fpga_buckets":
            return comp_levels()
        if isinstance(lv, list):
            return [float(v) for v in lv]
        return None

    def resolve_detector(self) -> dict:
        """Compressor detector time constants -> {name: coefficient} for the names that resolve."""
        det = (self.mapping.get("compressor") or {}).get("detector") or {}
        if not det:
            return {}
        taus = {"attack": det.get("attack_ms", 5), "release": det.get("release_ms", 150),
                "gain_attack": det.get("gain_ms", 2), "gain_release": det.get("gain_release_ms", det.get("gain_ms", 2))}
        out = {}
        for key, tau_ms in taus.items():
            name = self.params.first(det[key]) if det.get(key) else None
            if name:
                out[name] = tau_to_coef(float(tau_ms) / 1000.0, self.fs)
        return out

    def resolve_compressor(self) -> dict:
        cp = self.mapping.get("compressor")
        if not cp:
            return {"resolved": False}
        name = self.params.first(cp["points"])
        levels = self.comp_levels_list()
        count = len(levels) if levels is not None else int(cp.get("count", 54))
        out = {"resolved": name is not None, "name": name, "addr": None, "count": count, "warning": None,
               "level_start_db": cp.get("level_start_db", -133), "level_step_db": cp.get("level_step_db", 3),
               "levels": cp.get("levels"), "write": cp.get("write", "safeload"),
               "detector": self.resolve_detector(),
               "ranges": {k: cp.get(k, {}) for k in ("threshold", "ratio", "knee", "makeup")}}
        if name:
            addr = self.params.names[name]
            out["addr"] = addr
            later = [a for a in self.params.names.values() if a > addr]
            if later and min(later) - addr < count:
                out["warning"] = f"only {min(later) - addr} words free after {name}, table needs {count}"
        return out

    def master_scale(self) -> float:
        cfg = self.mapping["controls"].get("master_volume", {})
        if cfg.get("virtual") != "mixer_scale":
            return 1.0
        return db_to_lin(self.state["master"].get("master_volume", 0))

    def describe(self) -> dict:
        """Everything the UI needs to build itself."""
        controls = {}
        for name, cfg in self.mapping["controls"].items():
            entry = dict(cfg)
            if cfg.get("virtual") == "mixer_scale":
                entry["resolved"] = any(all(self.resolve_mixer(c)) for c in range(self.nch))
            elif cfg.get("section") == "channel":
                entry["resolved"] = [self.resolve_control(name, c) for c in range(self.nch)]
            else:
                entry["resolved"] = self.resolve_control(name)
            controls[name] = entry
        gr_pre, gr_post = self.resolve_gr()
        eq = {}
        for band in self.mapping["eq"]["bands"]:
            names = self.resolve_eq(band)
            eq[band] = {"names": names, "resolved": all(names.values()), **self.mapping["eq"]["bands"][band]}
        mixer = [dict(zip(("left", "right"), self.resolve_mixer(c))) for c in range(self.nch)]
        sl = self.resolve_safeload()
        return {
            "file": self.params.path,
            "mtime": self.params.mtime,
            "error": self.params.error,
            "count": len(self.params.names),
            "params": self.params.names,
            "fs": self.fs,
            "channels": self.nch,
            "controls": controls,
            "mixer": mixer,
            "eq": eq,
            "meters": self.meter_list(),
            "channel_meters": self.channel_meter_names(),
            "gain_reduction": {"pre": gr_pre, "post": gr_post, "gain": self.resolve_gr_gain()},
            "compressor": self.resolve_compressor(),
            "safeload": {k: sl[k] for k in ("data", "address", "num_lower", "num_upper")},
            # a mapping without a safeload section (FPGA) does not need one: not a problem to flag
            "safeload_ok": "safeload" not in self.mapping or all(sl[k] is not None for k in ("data", "address", "num_lower")),
            "registers": self.mapping["registers"],
            "backend": getattr(self.dsp, "backend", type(self.dsp).__name__),
        }

    # -- writes --------------------------------------------------------------
    def _write_param(self, name: str, value: float) -> dict:
        addr = self.params.names.get(name)
        if addr is None:
            raise KeyError(f"unknown parameter {name!r}")
        self.dsp.write_words(addr, [value])
        self.values[name] = value
        return {"name": name, "addr": addr, "value": value, "hex": f"{to_fixed(value):08X}"}

    def set_name(self, name: str, value: float) -> list[dict]:
        with self.lock:
            return [self._write_param(name, float(value))]

    def _mixer_writes(self, ch: int) -> list[dict]:
        st = self.state["channels"][ch]
        left, right = self.resolve_mixer(ch)
        gl, gr = pan_gains(st["level_db"], st["pan"], st["mute"])
        m = self.master_scale()
        gl, gr = gl * m, gr * m
        writes = []
        if left:
            writes.append(self._write_param(left, gl))
        if right:
            writes.append(self._write_param(right, gr))
        if not writes:
            raise KeyError(f"no mixer gains found for channel {ch}")
        return writes

    # -- stereo links --------------------------------------------------------
    def linked(self, ch: int) -> bool:
        return bool(self.state["links"][ch // 2])

    def partner(self, ch: int) -> int:
        return ch ^ 1

    def _enforce_link(self, pair: int, master_ch: int) -> None:
        """Make the pair consistent: odd channel (index 2*pair) hard left, even hard right,
        level and mute copied from master_ch to its partner. Input gain is left alone."""
        a, b = 2 * pair, 2 * pair + 1
        chans = self.state["channels"]
        chans[a]["pan"], chans[b]["pan"] = -1.0, 1.0
        src = chans[master_ch]
        for ch in (a, b):
            chans[ch]["level_db"] = src["level_db"]
            chans[ch]["mute"] = src["mute"]

    def set_control(self, control: str, channel, value) -> list[dict]:
        with self.lock:
            writes = []
            if control in ("level", "pan", "mute", "name"):
                if channel is None:
                    raise KeyError("channel required")
                ch = int(channel)
                if not 0 <= ch < self.nch:
                    raise KeyError(f"channel {ch} out of range")
                st = self.state["channels"][ch]
                both = self.linked(ch) and control in ("level", "mute")
                targets = (ch, self.partner(ch)) if both else (ch,)
                if control == "level":
                    v = NEG_INF_DB if value is None else max(NEG_INF_DB, min(float(value), 20.0))
                    for t in targets:
                        self.state["channels"][t]["level_db"] = v
                elif control == "pan":
                    if self.linked(ch):
                        raise KeyError(f"pan of channel {ch} is locked while its pair is linked")
                    st["pan"] = max(-1.0, min(1.0, float(value)))
                elif control == "mute":
                    for t in targets:
                        self.state["channels"][t]["mute"] = bool(value)
                else:
                    st["name"] = str(value)[:32]
                    self._save_state()
                    return []
                writes = []
                for t in targets:
                    writes += self._mixer_writes(t)
            elif control == "link":
                if channel is None:
                    raise KeyError("channel required")
                ch = int(channel)
                if not 0 <= ch < self.nch:
                    raise KeyError(f"channel {ch} out of range")
                pair = ch // 2
                self.state["links"][pair] = bool(value)
                if value:
                    self._enforce_link(pair, ch)
                writes = self._mixer_writes(2 * pair) + self._mixer_writes(2 * pair + 1)
            elif control in self.mapping["controls"] and self.mapping["controls"][control].get("virtual") == "mixer_scale":
                cfg = self.mapping["controls"][control]
                v = NEG_INF_DB if value is None else max(float(cfg.get("min", NEG_INF_DB)), min(float(value), float(cfg.get("max", 6))))
                self.state["master"][control] = v
                for ch in range(self.nch):
                    try:
                        writes += self._mixer_writes(ch)
                    except KeyError:
                        pass
                if not writes:
                    raise KeyError("no mixer gains found in the parameter file")
            else:
                cfg = self.mapping["controls"].get(control)
                if cfg is None:
                    raise KeyError(f"unknown control {control!r}")
                name = self.resolve_control(control, channel)
                if name is None:
                    raise KeyError(f"control {control!r} is not present in the parameter file")
                v = float(value)
                lin = db_to_lin(v) if cfg.get("kind") == "db" else (1.0 if v else 0.0) if cfg.get("kind") == "bool" else v
                writes = [self._write_param(name, lin)]
                if cfg.get("section") == "channel":
                    self.state["channels"][int(channel)][control] = v
                else:
                    self.state["master"][control] = v
            self._save_state()
            return writes

    def set_eq(self, band, kind=None, freq=None, gain_db=None, q=None) -> dict:
        band = str(band)
        with self.lock:
            if band not in self.state["eq"]:
                raise KeyError(f"unknown EQ band {band!r}")
            st = self.state["eq"][band]
            allowed = self.mapping["eq"]["bands"][band].get("types", ["peaking"])
            if kind is not None:
                if kind not in allowed:
                    raise KeyError(f"band {band} allows {allowed}, not {kind!r}")
                st["type"] = kind
            if freq is not None:
                st["freq"] = float(freq)
            if gain_db is not None:
                st["gain_db"] = float(gain_db)
            if q is not None:
                st["q"] = float(q)
            coefs = biquad(st["type"], st["freq"], st["gain_db"], st["q"], self.fs)
            names = self.resolve_eq(band)
            if not all(names.values()):
                raise KeyError(f"EQ band {band} has no coefficients in the parameter file")
            addrs = {c: self.params.names[n] for c, n in names.items()}
            order = sorted(addrs, key=addrs.get)
            base = addrs[order[0]]
            contiguous = [addrs[c] for c in order] == list(range(base, base + len(order)))
            sl = self.resolve_safeload()
            method = "safeload"
            if contiguous and all(sl[k] is not None for k in ("data", "address", "num_lower")):
                self.dsp.safeload(sl, base, [coefs[c] for c in order])
            else:
                method = "direct"
                for c in order:
                    self.dsp.write_words(addrs[c], [coefs[c]])
            for c, n in names.items():
                self.values[n] = coefs[c]
            self._save_state()
            return {"band": band, **st, "coefs": coefs, "names": names, "method": method, "target": base}

    def get_comp(self) -> dict:
        info = self.resolve_compressor()
        st = self.state["comp"]
        curve = None
        if info.get("resolved"):
            curve = self._comp_curve(st, info)
        return {**st, "curve": curve, "compressor": info}

    def _comp_curve(self, st: dict, info: dict) -> dict:
        dt = self.mapping["compressor"].get("default_table", {})
        return comp_curve(st["threshold"], st["ratio"], st["knee"], st["makeup"], info["count"],
                          info["level_start_db"], info["level_step_db"], dt.get("gain", 1.0), dt.get("last", 0.70710678),
                          levels=self.comp_levels_list())

    def _write_detector(self) -> list:
        """Send the compressor detector / gain smoothing coefficients (FPGA); [] when the mapping has none."""
        writes = []
        for name, coef in self.resolve_detector().items():
            writes.append(self._write_param(name, coef))
        return writes

    def set_comp(self, threshold=None, ratio=None, knee=None, makeup=None) -> dict:
        with self.lock:
            info = self.resolve_compressor()
            if not info.get("resolved"):
                raise KeyError("no compressor gain table in the parameter file")
            cp = self.mapping["compressor"]
            st = self.state["comp"]
            new = dict(st)
            if threshold is not None:
                new["threshold"] = max(cp["threshold"]["min"], min(float(threshold), cp["threshold"]["max"]))
            if ratio is not None:
                if isinstance(ratio, str) and ratio.lower() in ("inf", "infinity"):
                    new["ratio"] = "inf"
                else:
                    new["ratio"] = max(cp["ratio"]["min"], min(float(ratio), cp["ratio"]["max"]))
            if knee is not None:
                new["knee"] = max(cp["knee"]["min"], min(float(knee), cp["knee"]["max"]))
            if makeup is not None:
                new["makeup"] = max(cp["makeup"]["min"], min(float(makeup), cp["makeup"]["max"]))
            curve = self._comp_curve(new, info)
            base = info["addr"]
            gains = curve["gains"]
            sl = self.resolve_safeload()
            if info["write"] == "safeload" and all(sl[k] is not None for k in ("data", "address", "num_lower")):
                for off in range(0, len(gains), 5):
                    self.dsp.safeload(sl, base + off, gains[off:off + 5])
                method = "safeload"
                chunks = (len(gains) + 4) // 5
            else:
                self.dsp.write_words(base, gains)
                method = "direct"
                chunks = 1
            detector = self._write_detector()
            st.update(new)
            self.values[info["name"]] = gains[0]
            self._save_state()
            return {**st, "curve": curve, "compressor": info, "method": method, "chunks": chunks,
                    "detector": {w["name"]: w["value"] for w in detector}}

    def apply_all(self) -> dict:
        """Re-send every cached control to the DSP (after a SigmaStudio re-download)."""
        with self.lock:
            n = 0
            errors = []
            for pair, on in enumerate(self.state["links"]):
                if on:
                    self._enforce_link(pair, 2 * pair)
            for ch in range(self.nch):
                try:
                    n += len(self._mixer_writes(ch))
                except KeyError as exc:
                    errors.append(str(exc))
                for name, cfg in self.mapping["controls"].items():
                    if cfg.get("section") == "channel" and self.resolve_control(name, ch):
                        n += len(self.set_control(name, ch, self.state["channels"][ch].get(name, cfg.get("default", 0))))
            for name, cfg in self.mapping["controls"].items():
                if cfg.get("section") != "channel" and not cfg.get("virtual") and self.resolve_control(name):
                    n += len(self.set_control(name, None, self.state["master"].get(name, cfg.get("default", 0))))
            info = self.resolve_compressor()
            if info.get("resolved"):
                try:
                    n += info["count"] + len(info.get("detector") or {})
                    self.set_comp()                   # table plus detector coefficients, if any
                except KeyError as exc:
                    errors.append(str(exc))
            for band in self.state["eq"]:
                if not all(self.resolve_eq(band).values()):
                    continue                      # band not in this schematic
                try:
                    self.set_eq(band)
                    n += 5
                except KeyError as exc:
                    errors.append(str(exc))
            return {"writes": n, "errors": errors}

    # -- reads ---------------------------------------------------------------
    def meters(self) -> dict:
        mcfg = self.mapping["meters"]
        floor = float(mcfg.get("floor_db", -100))
        to_db = peak_to_db if mcfg.get("format", "mean_square") == "peak" else ms_to_db
        out = {"t": time.time(), "connected": False, "error": None, "meters": [], "channels": [None] * self.nch,
               "asrc_lock": None, "asrc_bits": [], "pll_lock": None, "core_status": None, "gain_reduction_db": None}
        try:
            dbs = {}
            for ch, name in enumerate(self.channel_meter_names()):
                if name:
                    out["channels"][ch] = to_db(self.dsp.read_words(self.params.names[name], 1)[0], floor)
            for name in self.meter_names():
                v = self.dsp.read_words(self.params.names[name], 1)[0]
                dbs[name] = to_db(v, floor)
                out["meters"].append({"name": name, "label": self.meter_label(name), "value": v, "db": dbs[name]})
            pre, post = self.resolve_gr()
            if pre in dbs and post in dbs and dbs[pre] > floor and dbs[post] > floor:
                out["gain_reduction_db"] = dbs[post] - dbs[pre]
            gain_name = self.resolve_gr_gain()
            if gain_name:
                gain = self.dsp.read_words(self.params.names[gain_name], 1)[0]
                if gain > 0:
                    makeup = self.state["comp"].get("makeup", 0) or 0
                    out["gain_reduction_db"] = 20.0 * math.log10(gain) - float(makeup)
            regs = self.mapping["registers"]
            if regs.get("asrc_lock"):
                lock = self.dsp.read_reg(int(regs["asrc_lock"], 0))
                out["asrc_lock"] = lock
                out["asrc_bits"] = [bool(lock >> i & 1) for i in range(8)]
            if regs.get("pll_lock"):
                out["pll_lock"] = self.dsp.read_reg(int(regs["pll_lock"], 0))
            if regs.get("core_status"):
                out["core_status"] = self.dsp.read_reg(int(regs["core_status"], 0))
            out["connected"] = True
        except DspError as exc:
            out["error"] = str(exc)
        return out

    def read_names(self, names) -> dict:
        out = {}
        for n in names:
            addr = self.params.names.get(n)
            if addr is not None:
                out[n] = self.dsp.read_words(addr, 1)[0]
        return out

    def reload(self) -> dict:
        with self.lock:
            self.params.load()
            return self.describe()

    def snapshot(self) -> dict:
        with self.lock:
            return {"state": json.loads(json.dumps(self.state)), "values": dict(self.values)}


# --------------------------------------------------------------------------- HTTP

class Handler(BaseHTTPRequestHandler):
    mixer: Mixer = None
    verbose = False
    protocol_version = "HTTP/1.1"

    quiet = False

    def log_message(self, fmt, *args):
        if self.quiet:
            return
        if self.verbose or not self.path.startswith("/api/meters"):
            super().log_message(fmt, *args)

    def _send(self, code: int, body, ctype="application/json"):
        if not isinstance(body, (bytes, bytearray)):
            body = json.dumps(body).encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _json_body(self):
        n = int(self.headers.get("Content-Length") or 0)
        raw = self.rfile.read(n) if n else b""
        if not raw:
            return {}
        try:
            return json.loads(raw)
        except ValueError as exc:
            raise ValueError(f"bad JSON body: {exc}") from exc

    def do_GET(self):
        path = urlparse(self.path).path
        try:
            if path == "/api/params":
                return self._send(200, self.mixer.describe())
            if path == "/api/state":
                return self._send(200, self.mixer.snapshot())
            if path == "/api/meters":
                return self._send(200, self.mixer.meters())
            if path == "/api/comp":
                return self._send(200, self.mixer.get_comp())
            if path == "/api/read":
                q = urlparse(self.path).query
                names = [p.split("=", 1)[1] for p in q.split("&") if p.startswith("name=")]
                return self._send(200, self.mixer.read_names(names))
            if path.startswith("/api/"):
                return self._send(404, {"error": "not found"})
            return self._static(path)
        except DspError as exc:
            return self._send(502, {"error": str(exc)})
        except Exception as exc:  # noqa: BLE001
            return self._send(500, {"error": f"{type(exc).__name__}: {exc}"})

    def do_POST(self):
        path = urlparse(self.path).path
        try:
            body = self._json_body()
            if path == "/api/set":
                if "name" in body:
                    writes = self.mixer.set_name(body["name"], body["value"])
                elif "control" in body:
                    writes = self.mixer.set_control(body["control"], body.get("channel"), body.get("value"))
                else:
                    return self._send(400, {"error": "need {name, value} or {control, channel, value}"})
                return self._send(200, {"ok": True, "writes": writes})
            if path == "/api/eq":
                res = self.mixer.set_eq(body.get("band"), body.get("type"), body.get("freq"), body.get("gain_db"), body.get("q"))
                return self._send(200, {"ok": True, **res})
            if path == "/api/comp":
                res = self.mixer.set_comp(body.get("threshold"), body.get("ratio"), body.get("knee"), body.get("makeup"))
                return self._send(200, {"ok": True, **res})
            if path == "/api/reload":
                return self._send(200, self.mixer.reload())
            if path == "/api/apply":
                return self._send(200, {"ok": True, **self.mixer.apply_all()})
            return self._send(404, {"error": "not found"})
        except (KeyError, ValueError, TypeError) as exc:
            return self._send(400, {"error": str(exc.args[0]) if exc.args else str(exc)})
        except DspError as exc:
            return self._send(502, {"error": str(exc)})
        except Exception as exc:  # noqa: BLE001
            return self._send(500, {"error": f"{type(exc).__name__}: {exc}"})

    def _static(self, path: str):
        if path in ("", "/"):
            path = "/index.html"
        full = os.path.normpath(os.path.join(STATIC_DIR, path.lstrip("/")))
        if not full.startswith(os.path.normpath(STATIC_DIR) + os.sep) or not os.path.isfile(full):
            return self._send(404, b"not found", "text/plain")
        ext = os.path.splitext(full)[1].lower()
        ctype = {".html": "text/html; charset=utf-8", ".js": "application/javascript", ".css": "text/css",
                 ".svg": "image/svg+xml", ".png": "image/png", ".json": "application/json"}.get(ext, "application/octet-stream")
        with open(full, "rb") as fh:
            return self._send(200, fh.read(), ctype)


def make_server(bind: str, port: int, mixer: Mixer, verbose=False, quiet=False) -> ThreadingHTTPServer:
    handler = type("BoundHandler", (Handler,), {"mixer": mixer, "verbose": verbose, "quiet": quiet})
    srv = ThreadingHTTPServer((bind, port), handler)
    srv.daemon_threads = True
    return srv


def load_mapping(path: str) -> dict:
    with open(path, "r", encoding="utf-8") as fh:
        return json.load(fh)


def build(dsp_hostport="127.0.0.1:8086", params_path=DEFAULT_PARAMS, mapping_path=DEFAULT_MAPPING, state_path=DEFAULT_STATE,
          fpga=None, baud=500000) -> Mixer:
    """Mixer on the TCPi DSP link, or on the Mojo FPGA serial port when `fpga` (a device path) is given."""
    if fpga:
        dsp = FpgaClient(fpga, baud)
        dsp.backend = f"FPGA on {fpga} ({baud} baud)"
    else:
        host, _, port = dsp_hostport.rpartition(":")
        dsp = TcpiClient(host or "127.0.0.1", int(port))
        dsp.backend = f"DSP via tcpi_server {dsp_hostport}"
    return Mixer(dsp, ParamMap(params_path), load_mapping(mapping_path), state_path or None)


def parse_args(argv=None) -> argparse.Namespace:
    """Command line; --params/--mapping/--state default to the FPGA files when --fpga is given."""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dsp", default="127.0.0.1:8086", help="tcpi_server host:port (default 127.0.0.1:8086)")
    ap.add_argument("--fpga", metavar="PORT", help="drive the Mojo FPGA mixer on this serial port (e.g. /dev/ttyACM2) instead of the DSP")
    ap.add_argument("--baud", type=int, default=500000, help="FPGA serial baud rate (default 500000)")
    ap.add_argument("--params", default=None, help=f"parameter name file (default ParamAddress.dat, with --fpga {os.path.basename(FPGA_PARAMS)})")
    ap.add_argument("--mapping", default=None, help=f"control -> parameter pattern config (default mapping.json, with --fpga {os.path.basename(FPGA_MAPPING)})")
    ap.add_argument("--state", default=None, help=f"where fader positions are persisted ('' to disable; default state.json, with --fpga {os.path.basename(FPGA_STATE)})")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--bind", default="127.0.0.1")
    ap.add_argument("-v", "--verbose", action="store_true", help="log meter polls too")
    args = ap.parse_args(argv)
    if args.params is None:
        args.params = FPGA_PARAMS if args.fpga else DEFAULT_PARAMS
    if args.mapping is None:
        args.mapping = FPGA_MAPPING if args.fpga else DEFAULT_MAPPING
    if args.state is None:
        args.state = FPGA_STATE if args.fpga else DEFAULT_STATE
    return args


def main(argv=None):
    args = parse_args(argv)
    try:
        mixer = build(args.dsp, args.params, args.mapping, args.state, fpga=args.fpga, baud=args.baud)
    except DspError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    d = mixer.describe()
    print(f"backend: {d['backend']}" + (f"  (error: {mixer.dsp.last_error})" if getattr(mixer.dsp, "last_error", None) else ""))
    print(f"parameters: {d['count']} from {os.path.normpath(d['file'])}" + (f"  (error: {d['error']})" if d["error"] else ""))
    cp = d["compressor"]
    print(f"channel meters: {sum(1 for n in d['channel_meters'] if n)}/{d['channels']}")
    print(f"meters: {[m['label'] for m in d['meters']] or 'none'}, safeload {'ok' if d['safeload_ok'] else 'MISSING'}, "
          f"compressor {cp['name'] + ' (' + str(cp['count']) + ' words)' if cp.get('resolved') else 'none'}"
          + (f"  WARNING: {cp['warning']}" if cp.get('warning') else ""))
    srv = make_server(args.bind, args.port, mixer, args.verbose)
    print(f"mixer UI on http://{args.bind}:{args.port}/  ->  {d['backend']}", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        srv.server_close()
        mixer.dsp.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
