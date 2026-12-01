#!/usr/bin/env python3
"""Tests for web/fpga_client.py and server.py --fpga, without hardware.

    python3 web/test_fpga.py

A fake serial object stands in for /dev/ttyACM2: it collects everything the
client writes and feeds prepared status packets (fpga/PROTOCOL.md) to the
client's reader thread. The web server runs in-process on a free port.
Nothing here opens a serial port or touches the DSP.
"""
from __future__ import annotations

import json
import math
import os
import shutil
import socket
import struct
import sys
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import fpga_client as fc  # noqa: E402
import server as srv  # noqa: E402

FS = 48000.0


# --------------------------------------------------------------------------- fakes

class FakeSerial:
    """In-memory serial port: write() appends to .written, feed() queues bytes for read()."""

    def __init__(self, timeout: float = 0.02):
        self.timeout = timeout
        self.written = bytearray()
        self.write_calls = 0
        self.closed = False
        self._in = bytearray()
        self._cond = threading.Condition()

    def write(self, data: bytes) -> int:
        self.written += bytes(data)
        self.write_calls += 1
        return len(data)

    def flush(self):
        pass

    def read(self, n: int = 1) -> bytes:
        with self._cond:
            if not self._in:
                self._cond.wait(self.timeout)
            data = bytes(self._in[:n])
            del self._in[:n]
            return data

    def feed(self, data: bytes) -> None:
        with self._cond:
            self._in += data
            self._cond.notify_all()

    def close(self):
        self.closed = True

    def clear(self):
        self.written.clear()
        self.write_calls = 0


def status_packet(meters=None, flags0=0, flags1=0, seq=0, wr_count=0, counters=None, version=2) -> bytes:
    """Build one 100-byte status packet: A5 5A ver seq wr flags0 flags1 rsv 6xu16 20xu32."""
    meters = list(meters or [])
    meters += [0] * (20 - len(meters))
    counters = list(counters or [])
    counters += [0] * (6 - len(counters))
    pkt = b"\xa5\x5a" + struct.pack(">BBBBBB", version, seq & 0xFF, wr_count & 0xFF, flags0, flags1, 0)
    pkt += struct.pack(">6H", *counters) + struct.pack(">20I", *meters)
    assert len(pkt) == 100, len(pkt)
    return pkt


def wait_for(pred, timeout: float = 2.0) -> bool:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return True
        time.sleep(0.005)
    return pred()


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


# --------------------------------------------------------------------------- unit: frames, levels

class FrameTests(unittest.TestCase):
    def test_frame_layout_and_checksum(self):
        # addr 0x0005, 1.0 = 0x01000000: CK = 00 ^ 05 ^ 01 ^ 00 ^ 00 ^ 00 = 0x04
        self.assertEqual(fc.frame(0x0005, 1.0), bytes.fromhex("c3 0005 01000000 04".replace(" ", "")))
        # addr 0x0123, -0.5 = 0xFF800000: CK = 01 ^ 23 ^ FF ^ 80 ^ 00 ^ 00 = 0x5D
        self.assertEqual(fc.frame(0x0123, -0.5), bytes.fromhex("c3 0123 ff800000 5d".replace(" ", "")))
        self.assertEqual(fc.frame(0x01FF, 0.0), bytes.fromhex("c3 01ff 00000000 fe".replace(" ", "")))
        f = fc.frame(0x0042, 0.123456)
        self.assertEqual(len(f), 8)
        self.assertEqual(f[0], 0xC3)
        ck = 0
        for b in f[1:7]:
            ck ^= b
        self.assertEqual(f[7], ck)

    def test_fixed_point_clamp(self):
        self.assertEqual(fc.to_fixed(1.0), srv.to_fixed(1.0))
        self.assertEqual(fc.frame(0, 1000.0)[3:7], bytes.fromhex("7fffffff"))
        self.assertEqual(fc.frame(0, -1000.0)[3:7], bytes.fromhex("80000000"))
        self.assertEqual(fc.frame(0, 127.99999994)[3:7], bytes.fromhex("7fffffff"))
        self.assertEqual(fc.frame(0, -128.0)[3:7], bytes.fromhex("80000000"))
        for v in (0.0, 1.0, -1.0, 0.5, 2.0, -3.75, 0.001):
            self.assertEqual(fc.to_fixed(v), srv.to_fixed(v), v)

    def test_address_range(self):
        fc.frame(0x000, 1.0)
        fc.frame(0x1FF, 1.0)
        for addr in (-1, 0x200, 0x213, 0xF000):
            with self.assertRaises(fc.DspError):
                fc.frame(addr, 1.0)

    def test_decode_frames(self):
        data = fc.frame(0x10, 1.0) + b"\x00garbage" + fc.frame(0x23, 0.5)
        bad = bytearray(fc.frame(0x30, 0.25))
        bad[7] ^= 0xFF                       # corrupt checksum: dropped like the FPGA does
        self.assertEqual(fc.decode_frames(data + bytes(bad)), [(0x10, 0x01000000), (0x23, 0x00800000)])

    def test_write_words_single_write_call_and_shadow(self):
        port = FakeSerial()
        c = fc.FpgaClient(port)
        try:
            c.write_words(0x10, [1.0, 0.5, -1.0])
            self.assertEqual(port.write_calls, 1)
            self.assertEqual(len(port.written), 24)
            self.assertEqual(fc.decode_frames(bytes(port.written)),
                             [(0x10, 0x01000000), (0x11, 0x00800000), (0x12, 0xFF000000)])
            self.assertEqual(c.shadow[0x10], 1.0)
            self.assertEqual(c.shadow[0x12], -1.0)
            self.assertEqual(c.read_words(0x10, 3), [1.0, 0.5, -1.0])
            # a value that does not fit 8.24 exactly reads back quantised
            c.write_words(0x00, [0.1])
            self.assertAlmostEqual(c.read_words(0x00)[0], 0.1, places=6)
            self.assertNotEqual(c.read_words(0x00)[0], 0.1)
            # safeload = stage the words at 0x080.. and commit {count << 16 | target} at 0x0A0, one write() call
            port.clear()
            c.safeload({"data": 1, "address": 2, "num_lower": 3, "settle_s": 0}, 0x40, [1.0, 0.0, 0.0, 0.0, 0.0])
            self.assertEqual(port.write_calls, 1)
            fr = fc.decode_frames(bytes(port.written))
            self.assertEqual([a for a, _ in fr], [0x80, 0x81, 0x82, 0x83, 0x84, 0xA0])
            self.assertEqual(fr[0][1], 1 << 24)
            self.assertEqual(fr[5][1], (5 << 16) | 0x40)
            self.assertEqual(c.read_words(0x40, 5), [1.0, 0.0, 0.0, 0.0, 0.0])     # shadow holds the target
            with self.assertRaises(ValueError):
                c.safeload({}, 0x40, [0.0] * 33)
            # anything outside the coefficient RAM is refused before a byte goes out
            port.clear()
            with self.assertRaises(fc.DspError):
                c.write_words(0x1FF, [1.0, 1.0])
            with self.assertRaises(fc.DspError):
                c.write_words(0x200, [1.0])
            with self.assertRaises(fc.DspError):
                c.write_words(0xF000, [1.0])
            self.assertEqual(len(port.written), 0)
        finally:
            c.close()
        self.assertTrue(port.closed)

    def test_defaults_from_protocol(self):
        c = fc.FpgaClient(FakeSerial())
        try:
            self.assertEqual(c.read_words(0x000, 16), [1.0] * 16)                       # gin
            self.assertEqual(c.read_words(0x010, 16), [1.0, 0.0] * 8)                   # gl: even channels
            self.assertEqual(c.read_words(0x020, 16), [0.0, 1.0] * 8)                   # gr: odd channels
            self.assertEqual(c.read_words(0x040, 20), [1.0, 0.0, 0.0, 0.0, 0.0] * 4)   # eq B0 = 1
            self.assertEqual(c.read_words(0x060, 4), [0.01, 0.0002, 0.01, 0.01])
            self.assertEqual(c.read_words(0x100, 256), [1.0] * 256)
            self.assertEqual(c.read_words(0x0FE, 2), [-1.0, 1.0])
            self.assertEqual(c.read_words(0x030, 16), [0.0] * 16)                       # unused words
        finally:
            c.close()


class CompLevelTests(unittest.TestCase):
    def test_bucket_centres(self):
        lv = fc.comp_levels()
        self.assertEqual(len(lv), 256)
        self.assertAlmostEqual(lv[0], 10 * math.log10(2 ** -24 * (1 + 0.5 / 8)), places=9)      # -71.98 dB
        self.assertAlmostEqual(lv[0], -71.98, places=1)
        # idx 191: p = 23, m = 7 -> ms = 2^-1 * (1 + 7.5/8) = 0.96875, just below 1.0 (0 dB)
        self.assertAlmostEqual(lv[191], 10 * math.log10(0.96875), places=9)
        self.assertLess(lv[191], 0.0)
        self.assertGreater(lv[192], 0.0)                                                      # p = 24, m = 0 -> 1.0625
        self.assertAlmostEqual(lv[255], 10 * math.log10(2 ** 7 * (1 + 7.5 / 8)), places=9)    # +23.9 dB
        self.assertTrue(all(b > a for a, b in zip(lv, lv[1:])))                               # monotonic
        # each octave is 8 buckets, so p steps by 3.0103 dB
        self.assertAlmostEqual(lv[8] - lv[0], 10 * math.log10(2), places=9)

    def test_comp_curve_with_levels(self):
        lv = fc.comp_levels()
        c = srv.comp_curve(-20, 4, 0, 0, default_last=1.0, levels=lv)
        self.assertEqual(len(c["gains"]), 256)
        self.assertEqual(c["levels"], lv)
        for k, L in enumerate(lv):
            e = 0.0 if L <= -20 else -0.75 * (L + 20)
            self.assertAlmostEqual(c["gain_db"][k], e, places=9)
            self.assertAlmostEqual(c["gains"][k], 10 ** (e / 20), places=9)
        self.assertEqual(srv.comp_curve(0, 1, 0, 0, default_last=1.0, levels=lv)["gains"], [1.0] * 256)
        # the start/step grid is untouched when no levels are given
        self.assertEqual(srv.comp_curve(0, 1)["levels"][:3], [-133, -130, -127])

    def test_tau_to_coef(self):
        self.assertAlmostEqual(fc.tau_to_coef(0.005), 1 - math.exp(-1 / (0.005 * 48000)), places=12)
        self.assertAlmostEqual(fc.tau_to_coef(0.150), 1 - math.exp(-1 / (0.150 * 48000)), places=12)
        self.assertEqual(fc.tau_to_coef(0), 1.0)


# --------------------------------------------------------------------------- unit: status stream

class StatusTests(unittest.TestCase):
    def setUp(self):
        self.port = FakeSerial()
        self.c = fc.FpgaClient(self.port)

    def tearDown(self):
        self.c.close()

    def test_no_packets(self):
        self.assertFalse(self.c.connected)
        with self.assertRaises(fc.DspError) as cm:
            self.c.read_words(0x200)
        self.assertIn("no status packets", str(cm.exception))
        with self.assertRaises(fc.DspError):
            self.c.read_reg(0xF000)
        self.c.read_words(0x000)                      # coefficients read fine without packets
        with self.assertRaises(fc.DspError):
            self.c.read_words(0x214)                  # between meters and registers: nothing

    def test_parse_and_resync(self):
        meters = [i * 0x00100000 for i in range(20)]
        meters[0] = 0x01000000
        pkt = status_packet(meters, flags0=0b0000_0111, flags1=0b101, seq=7, wr_count=42, counters=[1, 2, 3, 4, 5, 6])
        # garbage with a stray A5 5A plus a stale version-1 packet in front, then split delivery
        junk = b"\x00\xa5\x5a\x01\xff" + status_packet(version=1)[:60] + b"\xa5"
        self.port.feed(junk + pkt[:30])
        self.port.feed(pkt[30:])
        self.assertTrue(wait_for(lambda: self.c.packets == 1))
        st = self.c.status
        self.assertEqual((st["seq"], st["wr_count"], st["flags0"], st["flags1"]), (7, 42, 7, 5))
        self.assertEqual(st["counters"], [1, 2, 3, 4, 5, 6])
        self.assertEqual(st["meters"], meters)
        self.assertGreater(self.c.resyncs, 0)
        self.assertTrue(self.c.connected)
        # meters as floats, raw / 2^24
        self.assertEqual(self.c.read_words(0x200, 1), [1.0])
        self.assertEqual(self.c.read_words(0x201, 2), [1 / 16, 2 / 16])
        self.assertEqual(self.c.read_words(0x213, 1), [19 / 16])
        # registers
        self.assertEqual(self.c.read_reg(0xF000), 0xFF)          # both lanes locked
        self.assertEqual(self.c.read_reg(0xF001), 1)             # dpll
        self.assertEqual(self.c.read_reg(0xF002), 1)             # fresh
        self.assertEqual(self.c.read_reg(0xF003), 42)
        self.assertEqual(self.c.read_reg(0xF004), 7 | 5 << 8)
        self.assertEqual([self.c.read_reg(0xF010 + i) for i in range(6)], [1, 2, 3, 4, 5, 6])
        with self.assertRaises(fc.DspError):
            self.c.read_reg(0xF005)
        # the next packet replaces the first; back-to-back packets with a bad one in between
        self.port.feed(status_packet([5], flags0=0b010, seq=8, version=3) + status_packet([5], flags0=0b010, seq=8)
                       + status_packet([6], flags0=0b100, seq=9))
        self.assertTrue(wait_for(lambda: self.c.packets == 3))
        self.assertEqual(self.c.status["seq"], 9)
        self.assertEqual(self.c.read_words(0x200), [6 / 2 ** 24])
        self.assertEqual(self.c.read_reg(0xF000), 0)             # only dpll bit set: no lane locked
        self.assertEqual(self.c.read_reg(0xF001), 1)

    def test_lock_word(self):
        self.assertEqual(fc.lock_word(0b001), 0x0F)
        self.assertEqual(fc.lock_word(0b010), 0xF0)
        self.assertEqual(fc.lock_word(0b011), 0xFF)
        self.assertEqual(fc.lock_word(0b100), 0x00)
        self.assertEqual(fc.lock_word(0b1111_1101), 0x0F)

    def test_stale(self):
        self.port.feed(status_packet([1], flags0=1))
        self.assertTrue(wait_for(lambda: self.c.packets == 1))
        self.c.status["t"] -= 0.7                                # 0.7 s old: still usable, but 0xF002 reports stale
        self.assertEqual(self.c.read_reg(0xF002), 0)
        self.assertEqual(self.c.read_reg(0xF000), 0x0F)
        self.c.status["t"] -= 0.5                                # 1.2 s old: gone
        self.assertFalse(self.c.connected)
        with self.assertRaises(fc.DspError):
            self.c.read_words(0x200)
        self.assertEqual(self.c.read_words(0x000), [1.0])       # the shadow does not care

    def test_parse_status_rejects(self):
        with self.assertRaises(ValueError):
            fc.parse_status(b"\xa5\x5a" + bytes(97))
        with self.assertRaises(ValueError):
            fc.parse_status(status_packet(version=1))


# --------------------------------------------------------------------------- end to end over HTTP

class Env:
    """FpgaClient over a FakeSerial, a packet feeder thread and the web server, shared by HttpTests."""
    port = None
    client = None
    mixer = None
    http = None
    thread = None
    feeder = None
    stop = None
    base = None
    tmp = None
    meters = [0] * 20
    flags0 = 0
    flags1 = 0

    @classmethod
    def start(cls):
        cls.tmp = tempfile.mkdtemp(prefix="ultranet-fpga-test-")
        cls.port = FakeSerial()
        cls.client = fc.FpgaClient(cls.port)
        cls.client.backend = "FPGA (fake serial)"
        cls.mixer = srv.Mixer(cls.client, srv.ParamMap(srv.FPGA_PARAMS), srv.load_mapping(srv.FPGA_MAPPING),
                              os.path.join(cls.tmp, "state_fpga.json"))
        cls.stop = threading.Event()
        cls.feeder = threading.Thread(target=cls._feed, daemon=True)
        cls.feeder.start()
        port = free_port()
        cls.http = srv.make_server("127.0.0.1", port, cls.mixer, quiet=True)
        cls.thread = threading.Thread(target=cls.http.serve_forever, daemon=True)
        cls.thread.start()
        cls.base = f"http://127.0.0.1:{port}"

    @classmethod
    def _feed(cls):
        seq = 0
        while not cls.stop.is_set():
            cls.port.feed(status_packet(cls.meters, cls.flags0, cls.flags1, seq, cls.client.packets & 0xFF))
            seq += 1
            cls.stop.wait(0.02)

    @classmethod
    def settle(cls):
        """Wait until a packet built from the current Env.meters/flags has been parsed."""
        n = cls.client.packets
        wait_for(lambda: cls.client.packets >= n + 2)

    @classmethod
    def shutdown(cls):
        if cls.stop:
            cls.stop.set()
        if cls.http:
            cls.http.shutdown()
            cls.http.server_close()
        if cls.client:
            cls.client.close()
        if cls.tmp:
            shutil.rmtree(cls.tmp, ignore_errors=True)


def http(method: str, path: str, body=None):
    data = json.dumps(body).encode() if body is not None else None
    req = urllib.request.Request(Env.base + path, data=data, method=method,
                                 headers={"Content-Type": "application/json"} if data else {})
    try:
        with urllib.request.urlopen(req, timeout=5) as r:
            return r.status, json.loads(r.read() or b"null")
    except urllib.error.HTTPError as e:
        with e:
            return e.code, json.loads(e.read() or b"{}")


def written() -> list:
    """(addr, float) of every frame the fake port received since the last clear."""
    return [(a, fc.from_fixed(raw)) for a, raw in fc.decode_frames(bytes(Env.port.written))]


class HttpTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        Env.start()
        cls.names = Env.mixer.params.names

    @classmethod
    def tearDownClass(cls):
        Env.shutdown()

    def setUp(self):
        Env.port.clear()

    def test_params(self):
        code, d = http("GET", "/api/params")
        self.assertEqual(code, 200)
        self.assertEqual(d["count"], 95)
        self.assertEqual(d["channels"], 16)
        self.assertEqual(d["backend"], "FPGA (fake serial)")
        self.assertTrue(d["safeload_ok"])                        # no safeload needed on the FPGA
        self.assertEqual(d["controls"]["input_gain"]["resolved"], [f"Fpga.gin{i}" for i in range(16)])
        self.assertEqual(d["mixer"], [{"left": f"Fpga.gl{i:02d}", "right": f"Fpga.gr{i:02d}"} for i in range(16)])
        self.assertIs(d["controls"]["master_volume"]["resolved"], True)
        self.assertEqual(sorted(d["eq"]), ["1", "2", "3", "4"])
        for b in "1234":
            self.assertTrue(d["eq"][b]["resolved"], b)
            self.assertEqual(d["eq"][b]["names"], {c: f"Fpga.eq.{c}_{b}" for c in ("B0", "B1", "B2", "A1", "A2")})
        self.assertEqual(d["eq"]["1"]["types"], ["peaking", "lowshelf"])
        self.assertEqual(d["eq"]["4"]["types"], ["peaking", "highshelf"])
        self.assertEqual(d["eq"]["3"]["default"]["freq"], 4000)
        self.assertEqual([(m["name"], m["label"], m["addr"]) for m in d["meters"]],
                         [("Fpga.meter.outL", "Out L", 0x210), ("Fpga.meter.outR", "Out R", 0x211)])
        self.assertEqual(d["channel_meters"], [f"Fpga.meter.ch{i}" for i in range(16)])
        self.assertEqual(d["gain_reduction"], {"pre": None, "post": None, "gain": "Fpga.meter.gain"})
        cp = d["compressor"]
        self.assertTrue(cp["resolved"])
        self.assertEqual((cp["name"], cp["addr"], cp["count"], cp["write"], cp["levels"]),
                         ("Fpga.comp.table", 0x100, 256, "direct", "fpga_buckets"))
        self.assertIsNone(cp["warning"])
        self.assertEqual(sorted(cp["detector"]), ["Fpga.comp.att", "Fpga.comp.gatt", "Fpga.comp.grel", "Fpga.comp.rel"])
        self.assertEqual((d["registers"]["asrc_lock"], d["registers"]["pll_lock"], d["registers"]["core_status"]),
                         ("0xF000", "0xF001", "0xF002"))

    def test_fader_writes_gl_gr(self):
        code, r = http("POST", "/api/set", {"control": "pan", "channel": 3, "value": 0})
        self.assertEqual(code, 200, r)
        Env.port.clear()
        code, r = http("POST", "/api/set", {"control": "level", "channel": 3, "value": -6})
        self.assertEqual(code, 200, r)
        self.assertEqual([w["name"] for w in r["writes"]], ["Fpga.gl03", "Fpga.gr03"])
        w = written()
        self.assertEqual([a for a, _ in w], [0x013, 0x023])
        g = srv.db_to_lin(-6) * 2 ** -0.5
        self.assertAlmostEqual(w[0][1], g, places=6)
        self.assertAlmostEqual(w[1][1], g, places=6)
        self.assertEqual(Env.port.write_calls, 2)                # one write() per write_words()
        # hard right, then mute, then master volume scaling all 32 words
        Env.port.clear()
        http("POST", "/api/set", {"control": "pan", "channel": 3, "value": 1})
        w = written()
        self.assertEqual(w[0], (0x013, 0.0))
        self.assertAlmostEqual(w[1][1], srv.db_to_lin(-6), places=6)
        Env.port.clear()
        http("POST", "/api/set", {"control": "mute", "channel": 3, "value": True})
        self.assertEqual(written(), [(0x013, 0.0), (0x023, 0.0)])
        http("POST", "/api/set", {"control": "mute", "channel": 3, "value": False})
        Env.port.clear()
        code, r = http("POST", "/api/set", {"control": "master_volume", "value": -20})
        self.assertEqual(len(r["writes"]), 32)
        w = written()
        self.assertEqual(sorted(a for a, _ in w), list(range(0x010, 0x030)))
        self.assertAlmostEqual(dict(w)[0x023], srv.db_to_lin(-6) * 0.1, places=6)
        http("POST", "/api/set", {"control": "master_volume", "value": 0})
        # input gain goes to gin
        Env.port.clear()
        code, r = http("POST", "/api/set", {"control": "input_gain", "channel": 15, "value": 6})
        self.assertEqual(code, 200, r)
        self.assertEqual(r["writes"][0]["name"], "Fpga.gin15")
        self.assertEqual([a for a, _ in written()], [0x00F])
        self.assertAlmostEqual(written()[0][1], srv.db_to_lin(6), places=6)
        # shadow readback through the generic read endpoint
        code, rd = http("GET", "/api/read?name=Fpga.gin15&name=Fpga.gl03")
        self.assertAlmostEqual(rd["Fpga.gin15"], srv.db_to_lin(6), places=6)
        self.assertEqual(rd["Fpga.gl03"], 0.0)

    def test_stereo_link(self):
        a, b = 10, 11
        http("POST", "/api/set", {"control": "level", "channel": a, "value": -12})
        code, r = http("POST", "/api/set", {"control": "link", "channel": a, "value": True})
        self.assertEqual(code, 200, r)
        self.assertEqual(len(r["writes"]), 4)
        Env.port.clear()
        code, r = http("POST", "/api/set", {"control": "level", "channel": b, "value": -3})
        self.assertEqual(len(r["writes"]), 4)
        w = dict(written())
        g = srv.db_to_lin(-3)
        self.assertAlmostEqual(w[0x010 + a], g, places=6); self.assertEqual(w[0x020 + a], 0.0)
        self.assertEqual(w[0x010 + b], 0.0); self.assertAlmostEqual(w[0x020 + b], g, places=6)
        self.assertEqual(http("POST", "/api/set", {"control": "pan", "channel": a, "value": 0})[0], 400)
        http("POST", "/api/set", {"control": "link", "channel": a, "value": False})

    def test_eq_safeload_writes(self):
        code, r = http("POST", "/api/eq", {"band": 4, "type": "highshelf", "freq": 8000, "gain_db": -6, "q": 0.707})
        self.assertEqual(code, 200, r)
        self.assertEqual(r["method"], "safeload")                 # staged + committed on the FPGA
        self.assertEqual(r["target"], 0x040 + 15)
        fr = fc.decode_frames(bytes(Env.port.written))
        self.assertEqual([a for a, _ in fr], [0x080, 0x081, 0x082, 0x083, 0x084, 0x0A0])
        for (addr, raw), c in zip(fr[:5], ("B0", "B1", "B2", "A1", "A2")):
            self.assertAlmostEqual(fc.from_fixed(raw), r["coefs"][c], places=6, msg=c)
        self.assertEqual(fr[5][1], (5 << 16) | 0x04F)
        Env.port.clear()
        code, r = http("POST", "/api/eq", {"band": 1, "gain_db": 0})
        fr = fc.decode_frames(bytes(Env.port.written))
        self.assertEqual([(a, fc.from_fixed(v)) for a, v in fr[:5]], [(0x080, 1.0), (0x081, 0.0), (0x082, 0.0), (0x083, 0.0), (0x084, 0.0)])
        self.assertEqual(fr[5], (0x0A0, (5 << 16) | 0x040))
        self.assertEqual(http("POST", "/api/eq", {"band": 5, "gain_db": 1})[0], 400)
        self.assertEqual(http("POST", "/api/eq", {"band": 2, "type": "lowshelf"})[0], 400)

    def test_comp_table_and_detector(self):
        code, g = http("GET", "/api/comp")
        self.assertEqual(code, 200)
        self.assertEqual(len(g["curve"]["gains"]), 256)
        self.assertEqual(g["curve"]["levels"], fc.comp_levels())
        Env.port.clear()
        code, r = http("POST", "/api/comp", {"threshold": -20, "ratio": 4, "knee": 6, "makeup": 3})
        self.assertEqual(code, 200, r)
        self.assertEqual((r["method"], r["chunks"]), ("direct", 1))
        w = written()
        self.assertEqual(len(w), 260)
        self.assertEqual([a for a, _ in w[:256]], list(range(0x100, 0x200)))
        for (addr, v), e in zip(w[:256], r["curve"]["gains"]):
            self.assertAlmostEqual(v, e, places=6)
        self.assertEqual(Env.port.write_calls, 5)                 # one 2048-byte write plus four detector frames
        self.assertEqual(len(Env.port.written), 260 * 8)
        # detector coefficients 1 - exp(-1 / (tau fs)) for 5 ms, 150 ms, 2 ms, 2 ms
        det = dict(w[256:])
        exp = {0x060: 1 - math.exp(-1 / (0.005 * FS)), 0x061: 1 - math.exp(-1 / (0.150 * FS)),
               0x062: 1 - math.exp(-1 / (0.002 * FS)), 0x063: 1 - math.exp(-1 / (0.002 * FS))}
        self.assertEqual(sorted(det), sorted(exp))
        for addr, v in exp.items():
            self.assertAlmostEqual(det[addr], v, places=7, msg=hex(addr))
        self.assertAlmostEqual(r["detector"]["Fpga.comp.att"], exp[0x060], places=12)
        # curve shape: below the knee the table is make-up only, above it 3:1 of the way down
        gains = r["curve"]["gains"]
        mk = 10 ** (3 / 20)
        self.assertAlmostEqual(gains[0], mk, places=9)
        lv = fc.comp_levels()
        for k, L in enumerate(lv):
            if L >= -17:
                self.assertAlmostEqual(gains[k], 10 ** (-0.75 * (L + 20) / 20) * mk, places=9, msg=k)
        self.assertEqual(http("POST", "/api/comp", {"ratio": "inf"})[1]["ratio"], "inf")
        self.assertEqual(http("POST", "/api/comp", {"threshold": -200})[1]["threshold"], -60)
        # apply all: 16 gin + 32 mixer + 256 table + 4 detector + 4 x 5 eq words
        Env.port.clear()
        code, r = http("POST", "/api/apply", {})
        self.assertEqual(code, 200, r)
        self.assertEqual(r["errors"], [])
        self.assertEqual(r["writes"], 16 + 32 + 256 + 4 + 20)
        self.assertEqual(len(written()), 16 + 32 + 256 + 4 + 4 * 6)   # EQ: 4 bands x (5 staged + commit)

    def test_meters(self):
        Env.meters = [0] * 20
        Env.meters[0] = 0x01000000                  # 0 dBFS
        Env.meters[1] = 0x00800000                  # -6.02 dB
        Env.meters[15] = 0x00004189                 # 0.001 -> -60 dB
        Env.meters[16] = 0x00800000                 # Out L -6.02
        Env.meters[17] = 0x00400000                 # Out R -12.04
        Env.meters[18] = 0x00800000                 # gain 0.5 -> -6.02 dB reduction
        Env.meters[19] = 0x00100000
        Env.flags0 = 0b0000_0101                    # rx0 locked, dpll locked
        http("POST", "/api/comp", {"threshold": 0, "ratio": 1, "knee": 0, "makeup": 0})
        Env.settle()
        code, m = http("GET", "/api/meters")
        self.assertEqual(code, 200)
        self.assertTrue(m["connected"], m["error"])
        self.assertEqual(len(m["channels"]), 16)
        self.assertAlmostEqual(m["channels"][0], 0.0, places=6)
        self.assertAlmostEqual(m["channels"][1], -6.0206, places=3)
        self.assertAlmostEqual(m["channels"][15], -60.0, places=1)
        self.assertEqual(m["channels"][2:15], [-100.0] * 13)
        self.assertEqual([(x["name"], x["label"]) for x in m["meters"]], [("Fpga.meter.outL", "Out L"), ("Fpga.meter.outR", "Out R")])
        self.assertAlmostEqual(m["meters"][0]["db"], -6.0206, places=3)
        self.assertAlmostEqual(m["meters"][1]["db"], -12.0412, places=3)
        self.assertEqual(m["meters"][0]["value"], 0.5)
        self.assertAlmostEqual(m["gain_reduction_db"], -6.0206, places=3)
        self.assertEqual(m["asrc_lock"], 0x0F)
        self.assertEqual(m["asrc_bits"], [True] * 4 + [False] * 4)
        self.assertEqual(m["pll_lock"], 1)
        self.assertEqual(m["core_status"], 1)
        # make-up is taken out of the gain reduction reading
        http("POST", "/api/comp", {"makeup": 6})
        _, m = http("GET", "/api/meters")
        self.assertAlmostEqual(m["gain_reduction_db"], -6.0206 - 6, places=3)
        http("POST", "/api/comp", {"makeup": 0})
        # lane 1 only, dpll unlocked, gain meter 0 -> no GR reading
        Env.flags0 = 0b0000_0010
        Env.meters[18] = 0
        Env.settle()
        _, m = http("GET", "/api/meters")
        self.assertEqual(m["asrc_bits"], [False] * 4 + [True] * 4)
        self.assertEqual(m["pll_lock"], 0)
        self.assertIsNone(m["gain_reduction_db"])
        Env.flags0 = 0
        Env.meters = [0] * 20

    def test_meters_without_packets(self):
        port = FakeSerial()
        c = fc.FpgaClient(port)
        try:
            m = srv.Mixer(c, srv.ParamMap(srv.FPGA_PARAMS), srv.load_mapping(srv.FPGA_MAPPING), None)
            res = m.meters()
            self.assertFalse(res["connected"])
            self.assertIn("no status packets from the FPGA", res["error"])
            # writes still go out: the UI stays usable while the status stream is missing
            m.set_control("level", 0, -10)
            self.assertEqual(len(fc.decode_frames(bytes(port.written))), 2)
        finally:
            c.close()

    def test_state_persists(self):
        http("POST", "/api/set", {"control": "name", "channel": 0, "value": "Kick"})
        http("POST", "/api/set", {"control": "pan", "channel": 1, "value": -0.5})
        with open(os.path.join(Env.tmp, "state_fpga.json"), encoding="utf-8") as fh:
            saved = json.load(fh)
        self.assertEqual(saved["channels"][0]["name"], "Kick")
        self.assertEqual(saved["channels"][1]["pan"], -0.5)
        self.assertEqual(sorted(saved["eq"]), ["1", "2", "3", "4"])
        c2 = fc.FpgaClient(FakeSerial())
        try:
            m2 = srv.Mixer(c2, srv.ParamMap(srv.FPGA_PARAMS), srv.load_mapping(srv.FPGA_MAPPING), os.path.join(Env.tmp, "state_fpga.json"))
            self.assertEqual(m2.state["channels"][0]["name"], "Kick")
        finally:
            c2.close()


class CliTests(unittest.TestCase):
    def test_defaults_follow_backend(self):
        a = srv.parse_args([])
        self.assertIsNone(a.fpga)
        self.assertEqual((a.params, a.mapping, a.state), (srv.DEFAULT_PARAMS, srv.DEFAULT_MAPPING, srv.DEFAULT_STATE))
        a = srv.parse_args(["--fpga", "/dev/ttyACM9"])
        self.assertEqual(a.fpga, "/dev/ttyACM9")
        self.assertEqual((a.params, a.mapping, a.state), (srv.FPGA_PARAMS, srv.FPGA_MAPPING, srv.FPGA_STATE))
        self.assertEqual(a.baud, 500000)
        a = srv.parse_args(["--fpga", "/dev/ttyACM9", "--mapping", "x.json", "--state", ""])
        self.assertEqual((a.params, a.mapping, a.state), (srv.FPGA_PARAMS, "x.json", ""))
        self.assertTrue(os.path.exists(srv.FPGA_PARAMS))
        self.assertTrue(os.path.exists(srv.FPGA_MAPPING))

    def test_build_fpga_without_pyserial_or_port(self):
        """build(--fpga) with a path that does not exist: no exception, the port is retried in the background."""
        try:
            import serial  # noqa: F401
        except ImportError:
            with self.assertRaises(srv.DspError):
                srv.build(fpga="/nonexistent/ttyACM99", params_path=srv.FPGA_PARAMS, mapping_path=srv.FPGA_MAPPING, state_path=None)
            return
        m = srv.build(fpga="/nonexistent/ttyACM99", params_path=srv.FPGA_PARAMS, mapping_path=srv.FPGA_MAPPING, state_path=None)
        try:
            self.assertIsInstance(m.dsp, fc.FpgaClient)
            self.assertIn("FPGA on /nonexistent/ttyACM99", m.describe()["backend"])
            self.assertIsNotNone(m.dsp.last_error)
            res = m.meters()
            self.assertFalse(res["connected"])
            self.assertIn("not open", res["error"])
            with self.assertRaises(srv.DspError):
                m.set_control("level", 0, 0)
        finally:
            m.dsp.close()


if __name__ == "__main__":
    unittest.main(verbosity=2)
