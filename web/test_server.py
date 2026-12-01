#!/usr/bin/env python3
"""Tests for web/server.py against tcpi_server.py --mock on port 18086.

    python3 web/test_server.py

Starts the mock DSP server itself (unless something already listens on 18086),
starts the web server in-process on a free port with a temporary copy of
ParamAddress.dat that has a level meter and a master volume added, and talks
to it over HTTP. Nothing here touches the real DSP server on port 8086.
"""
from __future__ import annotations

import json
import os
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import server as srv  # noqa: E402

MOCK_PORT = 18086
TCPI = os.path.join(HERE, "..", "dsp", "tools", "tcpi_server.py")
PARAMS = os.path.join(HERE, "..", "dsp", "sigmastudio", "ultranet_mixer_IC 1", "ParamAddress.dat")

# lines appended to the copy of ParamAddress.dat used by the tests
EXTRA_PARAMS = [                 # addresses well above anything the schematic uses
    ("Level1.rms", 30000),
    ("Unmapped1.step", 30002),
]


def fnmatch_name(name: str, pattern: str) -> bool:
    import fnmatch
    return fnmatch.fnmatchcase(name, pattern)


def port_open(port: int) -> bool:
    with socket.socket() as s:
        s.settimeout(0.2)
        return s.connect_ex(("127.0.0.1", port)) == 0


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class Env:
    """Mock DSP + web server shared by all test classes."""
    mock_proc = None
    http = None
    thread = None
    mixer = None
    base = None
    tmp = None
    params_path = None

    @classmethod
    def start(cls):
        if not port_open(MOCK_PORT):
            cls.mock_proc = subprocess.Popen([sys.executable, TCPI, "--mock", "--port", str(MOCK_PORT)],
                                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            for _ in range(50):
                if port_open(MOCK_PORT):
                    break
                time.sleep(0.1)
            else:
                raise RuntimeError("mock tcpi_server did not come up on port 18086")
        cls.tmp = tempfile.mkdtemp(prefix="ultranet-web-test-")
        cls.params_path = os.path.join(cls.tmp, "ParamAddress.dat")
        shutil.copy(PARAMS, cls.params_path)
        with open(cls.params_path, encoding="utf-8") as fh:
            have_eq = "EQFilterSPS300Alg1." in fh.read()
        with open(cls.params_path, "a", encoding="utf-8") as fh:
            for name, addr in EXTRA_PARAMS:
                fh.write(f"{name}\t{addr}\r\n")
            if not have_eq:      # the schematic has no EQ at the moment: add one so the safeload path stays tested
                for band in (1, 2, 3):
                    for i, coef in enumerate(("B2", "B1", "B0", "A2", "A1")):
                        fh.write(f"EQFilterSPS300Alg1.{coef}_{band}\t{30100 + 5 * (band - 1) + i}\r\n")
        cls.mixer = srv.build(f"127.0.0.1:{MOCK_PORT}", cls.params_path, srv.DEFAULT_MAPPING, os.path.join(cls.tmp, "state.json"))
        port = free_port()
        cls.http = srv.make_server("127.0.0.1", port, cls.mixer, quiet=True)
        cls.thread = threading.Thread(target=cls.http.serve_forever, daemon=True)
        cls.thread.start()
        cls.base = f"http://127.0.0.1:{port}"

    @classmethod
    def stop(cls):
        if cls.http:
            cls.http.shutdown()
            cls.http.server_close()
        if cls.mixer:
            cls.mixer.dsp.close()
        if cls.mock_proc:
            cls.mock_proc.terminate()
            cls.mock_proc.wait(timeout=5)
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


def mock_read_words(addr: int, n: int):
    """Independent read of the mock's memory, bypassing the web server."""
    with socket.create_connection(("127.0.0.1", MOCK_PORT), timeout=2) as s:
        s.sendall(struct.pack(">BIBIHH", 0x0A, 14, 1, 4 * n, addr, 0))
        buf = b""
        while len(buf) < 14 + 4 * n:
            chunk = s.recv(4096)
            if not chunk:
                break
            buf += chunk
    assert buf[0] == 0x0B and buf[12] == 1, buf.hex()
    return [struct.unpack(">I", buf[14 + 4 * i:18 + 4 * i])[0] for i in range(n)]


# --------------------------------------------------------------------------- pure numerics

class FixedPointTests(unittest.TestCase):
    def test_known_values(self):
        self.assertEqual(srv.to_fixed(1.0), 0x01000000)
        self.assertEqual(srv.to_fixed(0.5), 0x00800000)
        self.assertEqual(srv.to_fixed(-1.0), 0xFF000000)
        self.assertEqual(srv.to_fixed(0.0), 0)
        self.assertEqual(srv.to_fixed(2.0), 0x02000000)

    def test_clamp(self):
        self.assertEqual(srv.to_fixed(1000.0), 0x7FFFFFFF)
        self.assertEqual(srv.to_fixed(-1000.0), 0x80000000)

    def test_roundtrip(self):
        for v in (0.0, 1.0, -1.0, 0.123456, -3.75, 127.9, -128.0):
            self.assertAlmostEqual(srv.from_fixed(srv.to_fixed(v)), v, places=6)

    def test_pack_unpack(self):
        data = srv.pack_words([1.0, -0.5])
        self.assertEqual(data, bytes.fromhex("01000000ff800000"))
        self.assertEqual(srv.unpack_words(data), [1.0, -0.5])

    def test_db(self):
        self.assertAlmostEqual(srv.db_to_lin(0), 1.0)
        self.assertAlmostEqual(srv.db_to_lin(-6.0206), 0.5, places=4)
        self.assertAlmostEqual(srv.db_to_lin(20), 10.0)
        self.assertEqual(srv.db_to_lin(-90), 0.0)
        self.assertEqual(srv.db_to_lin(None), 0.0)
        self.assertAlmostEqual(srv.lin_to_db(10.0), 20.0)
        self.assertAlmostEqual(srv.ms_to_db(1.0), 0.0)
        self.assertAlmostEqual(srv.ms_to_db(0.01), -20.0)
        self.assertEqual(srv.ms_to_db(0.0), -100.0)


class PanLawTests(unittest.TestCase):
    def test_centre(self):
        gl, gr = srv.pan_gains(0.0, 0.0)
        self.assertAlmostEqual(gl, 2 ** -0.5, places=9)
        self.assertAlmostEqual(gr, 2 ** -0.5, places=9)

    def test_hard_left_right(self):
        gl, gr = srv.pan_gains(0.0, -1.0)
        self.assertAlmostEqual(gl, 1.0)
        self.assertAlmostEqual(gr, 0.0)
        gl, gr = srv.pan_gains(0.0, 1.0)
        self.assertAlmostEqual(gl, 0.0)
        self.assertAlmostEqual(gr, 1.0)

    def test_constant_power(self):
        for pan in (-1, -0.7, -0.25, 0, 0.3, 0.9, 1):
            gl, gr = srv.pan_gains(-6.0, pan)
            self.assertAlmostEqual(gl * gl + gr * gr, srv.db_to_lin(-6.0) ** 2, places=9)

    def test_level_and_mute(self):
        gl, gr = srv.pan_gains(-20.0, -1.0)
        self.assertAlmostEqual(gl, 0.1)
        self.assertEqual(srv.pan_gains(0.0, 0.0, mute=True), (0.0, 0.0))
        self.assertEqual(srv.pan_gains(-90.0, 0.0), (0.0, 0.0))
        self.assertEqual(srv.pan_gains(None, 0.0), (0.0, 0.0))


class BiquadTests(unittest.TestCase):
    def test_flat(self):
        for kind in ("peaking", "lowshelf", "highshelf"):
            c = srv.biquad(kind, 1000, 0.0, 1.0)
            self.assertAlmostEqual(c["B0"], 1.0, places=6)
            for k in ("B1", "B2", "A1", "A2"):
                self.assertAlmostEqual(c[k], 0.0, places=6, msg=k)

    def test_peaking_1k_plus6_q1(self):
        # RBJ cookbook, fs 48 kHz, f0 1 kHz, +6 dB, Q 1, by hand:
        #   A = 10^(6/40) = 1.4125375446,  w0 = 2*pi*1000/48000 = 0.1308996939
        #   sin w0 = 0.1305261922, cos w0 = 0.9914448614, alpha = sin/(2Q) = 0.0652630961
        #   b0 = 1 + alpha*A = 1.0921866,   b2 = 1 - alpha*A = 0.9078134
        #   a0 = 1 + alpha/A = 1.0462012,   a2 = 1 - alpha/A = 0.9537988
        #   b1 = a1 = -2 cos w0 = -1.9828897
        c = srv.biquad("peaking", 1000, 6.0, 1.0, 48000)
        self.assertAlmostEqual(c["B0"], 1.0439531, places=6)
        self.assertAlmostEqual(c["B1"], -1.8953207, places=6)
        self.assertAlmostEqual(c["B2"], 0.8677223, places=6)
        self.assertAlmostEqual(c["A1"], 1.8953207, places=6)    # = -a1/a0 (ADI sign convention)
        self.assertAlmostEqual(c["A2"], -0.9116754, places=6)   # = -a2/a0

    def test_peaking_gain_at_centre(self):
        """|H(e^jw0)| of the ADI-convention biquad equals the requested gain."""
        import cmath
        for gain in (6.0, -12.0, 3.5):
            c = srv.biquad("peaking", 2000, gain, 2.0, 48000)
            z = cmath.exp(1j * 2 * cmath.pi * 2000 / 48000)
            h = (c["B0"] + c["B1"] / z + c["B2"] / z ** 2) / (1 - c["A1"] / z - c["A2"] / z ** 2)
            self.assertAlmostEqual(20 * cmath.log10(abs(h)).real, gain, places=6)

    def test_shelves(self):
        import cmath
        lo = srv.biquad("lowshelf", 200, 6.0, 0.707, 48000)
        hi = srv.biquad("highshelf", 5000, -6.0, 0.707, 48000)

        def mag_db(c, f):
            z = cmath.exp(1j * 2 * cmath.pi * f / 48000)
            h = (c["B0"] + c["B1"] / z + c["B2"] / z ** 2) / (1 - c["A1"] / z - c["A2"] / z ** 2)
            return 20 * cmath.log10(abs(h)).real
        self.assertAlmostEqual(mag_db(lo, 1.0), 6.0, places=2)       # DC is lifted by 6 dB
        self.assertAlmostEqual(mag_db(lo, 20000), 0.0, places=1)     # treble untouched
        self.assertAlmostEqual(mag_db(hi, 23000), -6.0, places=1)
        self.assertAlmostEqual(mag_db(hi, 20), 0.0, places=2)

    def test_bad_type(self):
        with self.assertRaises(ValueError):
            srv.biquad("notch", 1000, 3, 1)


class CompCurveTests(unittest.TestCase):
    LEVELS = [-133 + 3 * k for k in range(54)]

    def test_grid(self):
        c = srv.comp_curve(0, 1)
        self.assertEqual(len(c["gains"]), 54)
        self.assertEqual(c["levels"], self.LEVELS)
        self.assertEqual(c["levels"][31], -40)
        self.assertEqual(c["levels"][51], 20)

    def test_default_table(self):
        c = srv.comp_curve(0, 1, 0, 0)["gains"]
        self.assertEqual(c[:53], [1.0] * 53)
        self.assertAlmostEqual(c[53], 0.70710678)

    def test_hard_knee(self):
        c = srv.comp_curve(-20, 4, 0, 0)
        for k, L in enumerate(self.LEVELS):
            expect_db = 0.0 if L <= -20 else -0.75 * (L + 20)
            self.assertAlmostEqual(c["gain_db"][k], expect_db, places=9)
            self.assertAlmostEqual(c["gains"][k], min(10 ** (expect_db / 20), 0.70710678 if k == 53 else 1.0), places=9)
        self.assertAlmostEqual(c["gains"][38], 10 ** (-0.75 / 20), places=9)   # L = -19 dB
        self.assertAlmostEqual(c["gains"][51], 10 ** (-30 / 20), places=9)     # L = +20 dB -> -30 dB

    def test_soft_knee(self):
        T, R, W = -20.0, 4.0, 10.0
        c = srv.comp_curve(T, R, W, 0)
        slope = 1 - 1 / R
        for k, L in enumerate(self.LEVELS):
            if L <= T - W / 2:
                e = 0.0
            elif L >= T + W / 2:
                e = -slope * (L - T)
            else:
                e = -slope * (L - T + W / 2) ** 2 / (2 * W)
            self.assertAlmostEqual(c["gain_db"][k], e, places=9, msg=f"L={L}")
        # knee is continuous at both ends and half the hard-knee value at T
        self.assertAlmostEqual(c["gain_db"][36], 0.0)                       # L = -25 = T - W/2
        self.assertAlmostEqual(c["gain_db"][40], -slope * 7)                 # L = -13 >= T + W/2
        self.assertAlmostEqual(-slope * (0 + W / 2) ** 2 / (2 * W), -slope * W / 8)

    def test_inf_ratio_and_makeup(self):
        c = srv.comp_curve(-30, "inf", 0, 0)["gains"]
        self.assertAlmostEqual(c[35], 10 ** (-2 / 20))     # L = -28: 2 dB over threshold, fully squashed
        self.assertAlmostEqual(c[51], 10 ** (-50 / 20))
        # make-up is applied after the [0, 1] / default-table clamp and may exceed 1.0
        m = srv.comp_curve(-20, 4, 0, 6)["gains"]
        self.assertAlmostEqual(m[0], 10 ** (6 / 20))
        self.assertAlmostEqual(m[38], 10 ** ((6 - 0.75) / 20))
        self.assertAlmostEqual(m[53], min(10 ** (-0.75 * 46 / 20), 0.70710678) * 10 ** (6 / 20))   # L = +26 dB
        with self.assertRaises(ValueError):
            srv.comp_curve(-20, 0.5)

    def test_fixed_point_range(self):
        for g in srv.comp_curve(-10, 2, 6, 24)["gains"]:
            self.assertLessEqual(srv.to_fixed(g), 0x7FFFFFFF)
            self.assertGreaterEqual(g, 0.0)


class ParamMapTests(unittest.TestCase):
    def test_parse_real_file(self):
        pm = srv.ParamMap(PARAMS)
        pm.load()
        self.assertIsNone(pm.error)
        self.assertIn("ASRCInwithGainAlg2.gain0", pm.names)
        self.assertEqual(pm.names["__SafeLoad_Module__.data_SafeLoad"] + 5, pm.names["__SafeLoad_Module__.address_SafeLoad"])
        self.assertEqual(pm.first("ASRCInwithGainAlg2.gain{ch}", ch=7), "ASRCInwithGainAlg2.gain7")
        self.assertEqual(pm.first("NxNMixS3004p6Alg1.vol_01_{ch:02d}", ch=3), "NxNMixS3004p6Alg1.vol_01_03")
        self.assertEqual(len(pm.match("NxNMixS3004p6Alg1.vol_00_*")), 16)
        self.assertTrue(all(n.endswith(".rms") for n in pm.match("*.rms")))
        self.assertIsNone(pm.first("DoesNotExist*"))


# --------------------------------------------------------------------------- end to end

class HttpTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.names = Env.mixer.params.names

    def test_static_index(self):
        req = urllib.request.Request(Env.base + "/")
        with urllib.request.urlopen(req, timeout=5) as r:
            body = r.read().decode()
        self.assertIn("text/html", r.headers["Content-Type"])
        self.assertIn("Ultranet Mixer", body)
        self.assertEqual(http("GET", "/api/nope")[0], 404)
        for path in ("/../server.py", "/%2e%2e/server.py", "/nothing.html"):
            with self.assertRaises(urllib.error.HTTPError) as cm:
                urllib.request.urlopen(Env.base + path, timeout=5)
            cm.exception.close()
            self.assertEqual(cm.exception.code, 404, path)

    def test_params(self):
        code, d = http("GET", "/api/params")
        self.assertEqual(code, 200)
        self.assertEqual(d["count"], len(self.names))
        self.assertTrue(d["safeload_ok"])
        self.assertEqual(d["safeload"]["data"], self.names["__SafeLoad_Module__.data_SafeLoad"])
        self.assertEqual(d["controls"]["input_gain"]["resolved"][15], "ASRCInwithGainAlg2.gain15")
        self.assertEqual(d["mixer"][4], {"left": "NxNMixS3004p6Alg1.vol_00_04", "right": "NxNMixS3004p6Alg1.vol_01_04"})
        self.assertTrue(all(d["eq"][b]["resolved"] for b in ("1", "2", "3")))
        # meter and master volume come from the lines appended to the test copy
        meters = {m["name"]: m for m in d["meters"]}
        self.assertIn("Level1.rms", meters)
        self.assertEqual(meters["Level1.rms"]["label"], "Level1")
        self.assertEqual(meters["Level1.rms"]["addr"], 30000)          # unknown name: label = part before the dot
        self.assertIs(d["controls"]["master_volume"]["resolved"], True)  # virtual control, present when the mixer is
        self.assertEqual(d["controls"]["master_volume"]["virtual"], "mixer_scale")
        cp = d["compressor"]
        if cp["resolved"]:
            self.assertEqual(cp["count"], 54)
            self.assertIsNone(cp["warning"], cp)
            self.assertTrue(fnmatch_name(cp["name"], "*.points"))

    def test_channel_meter_mapping(self):
        names = Env.mixer.channel_meter_names()
        self.assertEqual(len(names), 16)
        expect = ["SingleBandLevelDetS3003.rms", "SingleBandLevelDetS3005.rms"] + [f"SingleBandLevelDetS300{k + 4}.rms" for k in range(2, 16)]
        self.assertEqual(srv.load_mapping(srv.DEFAULT_MAPPING)["meters"]["channels"], expect)
        self.assertEqual(expect[2], "SingleBandLevelDetS3006.rms")
        self.assertEqual(expect[15], "SingleBandLevelDetS30019.rms")
        for ch, n in enumerate(names):          # whatever the current file has: present names only
            self.assertIn(n, (None, expect[ch]))
        _, d = http("GET", "/api/params")
        self.assertEqual(d["channel_meters"], names)
        # channel detectors never show up in the master meter list
        self.assertFalse(set(m["name"] for m in d["meters"]) & set(n for n in names if n))
        # fallback: a name that is not in the file leaves that strip empty, a short list leaves the rest empty
        mp = srv.load_mapping(srv.DEFAULT_MAPPING)
        mp["meters"]["channels"] = ["Nope.rms", "Level1.rms", "SingleBandLevelDetS3006.rms"]
        m2 = srv.Mixer(srv.TcpiClient("127.0.0.1", MOCK_PORT), srv.ParamMap(Env.params_path), mp, None)
        n2 = m2.channel_meter_names()
        self.assertEqual(n2[0], None)
        self.assertEqual(n2[1], "Level1.rms")
        self.assertEqual(n2[2], "SingleBandLevelDetS3006.rms" if "SingleBandLevelDetS3006.rms" in self.names else None)
        self.assertEqual(n2[3:], [None] * 13)
        m2.dsp.write_words(30000, [0.01])
        res = m2.meters()
        self.assertTrue(res["connected"])
        self.assertEqual(len(res["channels"]), 16)
        self.assertIsNone(res["channels"][0])
        self.assertAlmostEqual(res["channels"][1], -20.0, places=4)
        self.assertEqual(res["channels"][3:], [None] * 13)
        self.assertNotIn("Level1.rms", [x["name"] for x in res["meters"]])   # now a channel meter, not a master one
        m2.dsp.close()

    def test_channel_meter_array(self):
        names = Env.mixer.channel_meter_names()
        present = [ch for ch, n in enumerate(names) if n]
        if len(present) < 2:
            self.skipTest("fewer than two channel detectors in ParamAddress.dat")
        a, b = present[0], present[-1]
        Env.mixer.dsp.write_words(self.names[names[a]], [0.1])     # -10 dB
        Env.mixer.dsp.write_words(self.names[names[b]], [0.001])   # -30 dB
        code, m = http("GET", "/api/meters")
        self.assertEqual(code, 200)
        self.assertEqual(len(m["channels"]), 16)
        self.assertAlmostEqual(m["channels"][a], -10.0, places=4)
        self.assertAlmostEqual(m["channels"][b], -30.0, places=3)   # 0.001 is not exact in 8.24
        for ch in range(16):
            if ch in (a, b):
                continue
            self.assertEqual(m["channels"][ch], -100.0 if names[ch] else None)
        Env.mixer.dsp.write_words(self.names[names[a]], [0.0])
        Env.mixer.dsp.write_words(self.names[names[b]], [0.0])

    def test_meter_labels(self):
        m = Env.mixer
        self.assertEqual(m.meter_label("SingleBandLevelDetS3001.rms"), "Master L")
        self.assertEqual(m.meter_label("SingleBandLevelDetS3002.rms"), "Master R")
        self.assertEqual(m.meter_label("SingleBandLevelDetS3004.rms"), "Master R post-comp")
        self.assertEqual(m.meter_label("TwoChanRMSNoPostGainS300_FullRange1.rms"), "Comp detector")
        self.assertEqual(m.meter_label("Whatever9.rms"), "Whatever9")

    def test_set_by_name(self):
        code, r = http("POST", "/api/set", {"name": "ASRCInwithGainAlg2.gain5", "value": 0.5})
        self.assertEqual(code, 200, r)
        self.assertEqual(r["writes"][0]["hex"], "00800000")
        self.assertEqual(mock_read_words(self.names["ASRCInwithGainAlg2.gain5"], 1), [0x00800000])
        code, r = http("POST", "/api/set", {"name": "NoSuch.param", "value": 1})
        self.assertEqual(code, 400)
        code, r = http("POST", "/api/set", {"value": 1})
        self.assertEqual(code, 400)

    def test_input_gain_db(self):
        code, r = http("POST", "/api/set", {"control": "input_gain", "channel": 2, "value": -6.0206})
        self.assertEqual(code, 200, r)
        self.assertEqual(r["writes"][0]["name"], "ASRCInwithGainAlg2.gain2")
        self.assertAlmostEqual(srv.from_fixed(mock_read_words(self.names["ASRCInwithGainAlg2.gain2"], 1)[0]), 0.5, places=4)
        _, s = http("GET", "/api/state")
        self.assertAlmostEqual(s["state"]["channels"][2]["input_gain"], -6.0206)

    def test_level_pan_mute(self):
        L, R = self.names["NxNMixS3004p6Alg1.vol_00_07"], self.names["NxNMixS3004p6Alg1.vol_01_07"]
        code, r = http("POST", "/api/set", {"control": "level", "channel": 7, "value": 0})
        self.assertEqual(code, 200, r)
        self.assertEqual({w["name"] for w in r["writes"]}, {"NxNMixS3004p6Alg1.vol_00_07", "NxNMixS3004p6Alg1.vol_01_07"})
        self.assertAlmostEqual(srv.from_fixed(mock_read_words(L, 1)[0]), 2 ** -0.5, places=6)
        self.assertAlmostEqual(srv.from_fixed(mock_read_words(R, 1)[0]), 2 ** -0.5, places=6)
        http("POST", "/api/set", {"control": "pan", "channel": 7, "value": 1})
        self.assertEqual(mock_read_words(L, 1), [0])
        self.assertAlmostEqual(srv.from_fixed(mock_read_words(R, 1)[0]), 1.0, places=6)
        http("POST", "/api/set", {"control": "level", "channel": 7, "value": -20})
        self.assertAlmostEqual(srv.from_fixed(mock_read_words(R, 1)[0]), 0.1, places=6)
        http("POST", "/api/set", {"control": "mute", "channel": 7, "value": True})
        self.assertEqual(mock_read_words(L, 1), [0])
        self.assertEqual(mock_read_words(R, 1), [0])
        http("POST", "/api/set", {"control": "mute", "channel": 7, "value": False})
        self.assertAlmostEqual(srv.from_fixed(mock_read_words(R, 1)[0]), 0.1, places=6)
        http("POST", "/api/set", {"control": "level", "channel": 7, "value": -90})   # fader at the bottom = off
        self.assertEqual(mock_read_words(R, 1), [0])
        self.assertEqual(http("POST", "/api/set", {"control": "level", "channel": 16, "value": 0})[0], 400)
        self.assertEqual(http("POST", "/api/set", {"control": "level", "value": 0})[0], 400)

    def test_stereo_link(self):
        N = self.names
        a, b = 10, 11                      # Ch 11 (left) + Ch 12 (right)
        La, Ra = N[f"NxNMixS3004p6Alg1.vol_00_{a:02d}"], N[f"NxNMixS3004p6Alg1.vol_01_{a:02d}"]
        Lb, Rb = N[f"NxNMixS3004p6Alg1.vol_00_{b:02d}"], N[f"NxNMixS3004p6Alg1.vol_01_{b:02d}"]
        rd = lambda addr: srv.from_fixed(mock_read_words(addr, 1)[0])
        http("POST", "/api/set", {"control": "master_volume", "value": 0})
        http("POST", "/api/set", {"control": "level", "channel": a, "value": -6})
        http("POST", "/api/set", {"control": "level", "channel": b, "value": -12})
        http("POST", "/api/set", {"control": "pan", "channel": a, "value": 0.3})
        http("POST", "/api/set", {"control": "input_gain", "channel": a, "value": 3})
        http("POST", "/api/set", {"control": "input_gain", "channel": b, "value": -3})
        # link via the even channel: its level wins, pans forced hard L / hard R
        code, r = http("POST", "/api/set", {"control": "link", "channel": b, "value": True})
        self.assertEqual(code, 200, r)
        self.assertEqual(len(r["writes"]), 4)
        _, st = http("GET", "/api/state")
        self.assertTrue(st["state"]["links"][5])
        ca, cb = st["state"]["channels"][a], st["state"]["channels"][b]
        self.assertEqual((ca["level_db"], cb["level_db"]), (-12, -12))
        self.assertEqual((ca["pan"], cb["pan"]), (-1.0, 1.0))
        g = srv.db_to_lin(-12)
        self.assertAlmostEqual(rd(La), g, places=6); self.assertAlmostEqual(rd(Ra), 0.0)
        self.assertAlmostEqual(rd(Lb), 0.0);         self.assertAlmostEqual(rd(Rb), g, places=6)
        # fader lock: moving either one moves both (four mixer words written)
        code, r = http("POST", "/api/set", {"control": "level", "channel": a, "value": -3})
        self.assertEqual(len(r["writes"]), 4)
        g = srv.db_to_lin(-3)
        self.assertAlmostEqual(rd(La), g, places=6); self.assertAlmostEqual(rd(Rb), g, places=6)
        self.assertEqual(rd(Ra), 0.0); self.assertEqual(rd(Lb), 0.0)
        _, st = http("GET", "/api/state")
        self.assertEqual(st["state"]["channels"][b]["level_db"], -3)
        # pan is locked while linked
        code, r = http("POST", "/api/set", {"control": "pan", "channel": a, "value": 0})
        self.assertEqual(code, 400); self.assertIn("locked", r["error"])
        self.assertAlmostEqual(rd(La), g, places=6); self.assertEqual(rd(Ra), 0.0)
        # mute acts on both
        http("POST", "/api/set", {"control": "mute", "channel": b, "value": True})
        self.assertEqual([rd(x) for x in (La, Ra, Lb, Rb)], [0.0] * 4)
        _, st = http("GET", "/api/state")
        self.assertTrue(st["state"]["channels"][a]["mute"] and st["state"]["channels"][b]["mute"])
        http("POST", "/api/set", {"control": "mute", "channel": a, "value": False})
        self.assertAlmostEqual(rd(La), g, places=6); self.assertAlmostEqual(rd(Rb), g, places=6)
        # input gain stays per channel
        code, r = http("POST", "/api/set", {"control": "input_gain", "channel": a, "value": 6})
        self.assertEqual([w["name"] for w in r["writes"]], [f"ASRCInwithGainAlg2.gain{a}"])
        _, st = http("GET", "/api/state")
        self.assertEqual(st["state"]["channels"][a]["input_gain"], 6)
        self.assertEqual(st["state"]["channels"][b]["input_gain"], -3)
        self.assertAlmostEqual(rd(N[f"ASRCInwithGainAlg2.gain{b}"]), srv.db_to_lin(-3), places=6)
        # persisted, and apply re-enforces the pair
        with open(os.path.join(Env.tmp, "state.json"), encoding="utf-8") as fh:
            self.assertTrue(json.load(fh)["links"][5])
        Env.mixer.state["channels"][a]["pan"] = 0.0           # simulate stale state
        http("POST", "/api/apply", {})
        self.assertEqual(Env.mixer.state["channels"][a]["pan"], -1.0)
        self.assertAlmostEqual(rd(La), g, places=6); self.assertEqual(rd(Ra), 0.0)
        # unlink keeps values, makes everything independent again
        code, r = http("POST", "/api/set", {"control": "link", "channel": a, "value": False})
        self.assertEqual(code, 200, r)
        _, st = http("GET", "/api/state")
        self.assertFalse(st["state"]["links"][5])
        self.assertEqual((st["state"]["channels"][a]["pan"], st["state"]["channels"][b]["pan"]), (-1.0, 1.0))
        code, r = http("POST", "/api/set", {"control": "level", "channel": a, "value": -20})
        self.assertEqual(len(r["writes"]), 2)
        self.assertAlmostEqual(rd(Rb), g, places=6)                        # partner untouched
        self.assertEqual(http("POST", "/api/set", {"control": "pan", "channel": a, "value": 0})[0], 200)
        self.assertEqual(http("POST", "/api/set", {"control": "link", "channel": 16, "value": True})[0], 400)
        self.assertEqual(http("POST", "/api/set", {"control": "link", "value": True})[0], 400)
        # reloading state.json re-enforces a linked pair
        http("POST", "/api/set", {"control": "link", "channel": 2, "value": True})
        m2 = srv.Mixer(srv.TcpiClient("127.0.0.1", MOCK_PORT), srv.ParamMap(Env.params_path), srv.load_mapping(srv.DEFAULT_MAPPING),
                       os.path.join(Env.tmp, "state.json"))
        self.assertTrue(m2.state["links"][1])
        self.assertEqual((m2.state["channels"][2]["pan"], m2.state["channels"][3]["pan"]), (-1.0, 1.0))
        m2.dsp.close()
        http("POST", "/api/set", {"control": "link", "channel": 2, "value": False})

    def test_master_volume_scales_mixer(self):
        L, R = self.names["NxNMixS3004p6Alg1.vol_00_09"], self.names["NxNMixS3004p6Alg1.vol_01_09"]
        http("POST", "/api/set", {"control": "level", "channel": 9, "value": 0})
        http("POST", "/api/set", {"control": "pan", "channel": 9, "value": 0})
        code, r = http("POST", "/api/set", {"control": "master_volume", "value": -20})
        self.assertEqual(code, 200, r)
        self.assertEqual(len(r["writes"]), 32)                       # all mixer gains rewritten
        self.assertAlmostEqual(srv.from_fixed(mock_read_words(L, 1)[0]), 2 ** -0.5 * 0.1, places=6)
        self.assertAlmostEqual(srv.from_fixed(mock_read_words(R, 1)[0]), 2 ** -0.5 * 0.1, places=6)
        # later per-channel moves include the master scale
        http("POST", "/api/set", {"control": "pan", "channel": 9, "value": -1})
        self.assertAlmostEqual(srv.from_fixed(mock_read_words(L, 1)[0]), 0.1, places=6)
        code, r = http("POST", "/api/set", {"control": "master_volume", "value": 6})
        self.assertAlmostEqual(srv.from_fixed(mock_read_words(L, 1)[0]), 10 ** (6 / 20), places=6)
        code, r = http("POST", "/api/set", {"control": "master_volume", "value": 20})   # clamped to +6
        self.assertAlmostEqual(srv.from_fixed(mock_read_words(L, 1)[0]), 10 ** (6 / 20), places=6)
        http("POST", "/api/set", {"control": "master_volume", "value": -90})
        self.assertEqual(mock_read_words(L, 1), [0])
        http("POST", "/api/set", {"control": "master_volume", "value": 0})
        self.assertAlmostEqual(srv.from_fixed(mock_read_words(L, 1)[0]), 1.0, places=6)
        _, st = http("GET", "/api/state")
        self.assertEqual(st["state"]["master"]["master_volume"], 0)
        code, r = http("POST", "/api/set", {"control": "comp_ratio", "value": 4})
        self.assertEqual(code, 400)

    def test_compressor_table(self):
        info = Env.mixer.resolve_compressor()
        if not info["resolved"]:
            self.skipTest("no compressor .points in ParamAddress.dat")
        base, sl = info["addr"], Env.mixer.resolve_safeload()
        code, r = http("GET", "/api/comp")
        self.assertEqual(code, 200)
        self.assertEqual(len(r["curve"]["gains"]), 54)
        code, r = http("POST", "/api/comp", {"threshold": -20, "ratio": 4, "knee": 0, "makeup": 0})
        self.assertEqual(code, 200, r)
        self.assertEqual((r["method"], r["chunks"]), ("safeload", 11))
        # the mock does not execute safeloads, so the table itself stays untouched ...
        self.assertEqual(mock_read_words(base, 54), [0] * 54)
        # ... and the safeload registers hold the last chunk: 4 words at points+50
        self.assertEqual(mock_read_words(sl["address"], 1), [base + 50])
        self.assertEqual(mock_read_words(sl["num_lower"], 1), [4])
        words = mock_read_words(sl["data"], 4)
        for w, e in zip(words, r["curve"]["gains"][50:54]):
            self.assertAlmostEqual(srv.from_fixed(w), e, places=6)
        self.assertAlmostEqual(srv.from_fixed(words[3]), min(10 ** (-0.75 * 46 / 20), 0.70710678), places=6)
        code, r = http("POST", "/api/comp", {"ratio": "inf"})
        self.assertEqual(code, 200, r)
        self.assertEqual(r["ratio"], "inf")
        self.assertEqual(r["threshold"], -20)                     # unchanged fields keep their value
        _, g = http("GET", "/api/comp")
        self.assertEqual(g["ratio"], "inf")
        self.assertEqual(http("POST", "/api/comp", {"ratio": "fast"})[0], 400)
        self.assertEqual(http("POST", "/api/comp", {"threshold": -200})[1]["threshold"], -60)   # clamped

    def test_compressor_safeload_frames(self):
        """All eleven chunks go out as safeloads at points+0, +5, ... +50 (5,5,...,5,4 words)."""
        sent = []

        class FakeSock:
            def sendall(self, b): sent.append(bytes(b))
            def setsockopt(self, *a): pass
            def close(self): pass
        m = srv.Mixer(srv.TcpiClient("127.0.0.1", 1), srv.ParamMap(Env.params_path), srv.load_mapping(srv.DEFAULT_MAPPING), None)
        info = m.resolve_compressor()
        if not info["resolved"]:
            self.skipTest("no compressor .points in ParamAddress.dat")
        m.dsp.sock = FakeSock()
        m.mapping["safeload"]["settle_ms"] = 0
        r = m.set_comp(-10, 2, 6, 3)
        sl = m.resolve_safeload()
        self.assertEqual(len(sent), 33)
        for i in range(11):
            data, addr, num = sent[3 * i], sent[3 * i + 1], sent[3 * i + 2]
            n = 4 if i == 10 else 5
            self.assertEqual(data[:14], struct.pack(">BBBIBIH", 9, 0, 0, 14 + 4 * n, 1, 4 * n, sl["data"]))
            self.assertEqual(srv.unpack_words(data[14:]), [srv.from_fixed(srv.to_fixed(g)) for g in r["curve"]["gains"][5 * i:5 * i + n]])
            self.assertEqual(addr, struct.pack(">BBBIBIHI", 9, 0, 0, 18, 1, 4, sl["address"], info["addr"] + 5 * i))
            self.assertEqual(num, struct.pack(">BBBIBIHI", 9, 0, 0, 18, 1, 4, sl["num_lower"], n))

    def test_eq_safeload_sequence(self):
        sl = Env.mixer.resolve_safeload()
        b2 = self.names["EQFilterSPS300Alg1.B2_2"]
        # make sure the coefficient words are untouched before and after: the mock does
        # not execute safeloads, so a direct write would show up there
        self.assertEqual(mock_read_words(b2, 5), [0, 0, 0, 0, 0])
        code, r = http("POST", "/api/eq", {"band": 2, "type": "peaking", "freq": 1000, "gain_db": 6, "q": 1})
        self.assertEqual(code, 200, r)
        self.assertEqual(r["method"], "safeload")
        self.assertEqual(r["target"], b2)
        self.assertEqual(mock_read_words(b2, 5), [0, 0, 0, 0, 0])
        # data_SafeLoad holds the five coefficients in address order B2, B1, B0, A2, A1
        words = mock_read_words(sl["data"], 5)
        expect = [r["coefs"][k] for k in ("B2", "B1", "B0", "A2", "A1")]
        for w, e in zip(words, expect):
            self.assertAlmostEqual(srv.from_fixed(w), e, places=6)
        self.assertAlmostEqual(srv.from_fixed(words[2]), 1.0439531, places=6)
        self.assertEqual(mock_read_words(sl["address"], 1), [b2])
        self.assertEqual(mock_read_words(sl["num_lower"], 1), [5])
        # flat again: identity coefficients land in the safeload buffer
        code, r = http("POST", "/api/eq", {"band": 2, "gain_db": 0})
        self.assertEqual(code, 200, r)
        self.assertEqual(mock_read_words(sl["data"], 5), [0, 0, 0x01000000, 0, 0])
        self.assertEqual(r["freq"], 1000.0)          # unchanged fields keep their cached value
        # every section must resolve to its own contiguous block
        for band in ("1", "3"):
            code, r = http("POST", "/api/eq", {"band": band, "freq": 100, "gain_db": -3, "q": 0.7})
            self.assertEqual(code, 200, r)
            self.assertEqual(mock_read_words(sl["address"], 1), [self.names[f"EQFilterSPS300Alg1.B2_{band}"]])
        self.assertEqual(http("POST", "/api/eq", {"band": 9, "gain_db": 1})[0], 400)
        self.assertEqual(http("POST", "/api/eq", {"band": 2, "type": "lowshelf"})[0], 400)   # band 2 is peaking only
        self.assertEqual(http("POST", "/api/eq", {"band": 1, "type": "lowshelf", "gain_db": 2})[0], 200)

    def test_safeload_frames(self):
        """Byte-exact check of the three frames the client emits for a safeload."""
        sent = []

        class FakeSock:
            def sendall(self, b): sent.append(bytes(b))
            def setsockopt(self, *a): pass
            def close(self): pass
        c = srv.TcpiClient("127.0.0.1", 1)
        c.sock = FakeSock()
        c.safeload({"data": 24576, "address": 24581, "num_lower": 24582, "settle_s": 0}, 24584, [1.0, -1.0, 0.5])
        self.assertEqual(len(sent), 3)
        self.assertEqual(sent[0], bytes.fromhex("09 00 00 0000001a 01 0000000c 6000 01000000 ff000000 00800000".replace(" ", "")))
        self.assertEqual(sent[1], bytes.fromhex("09 00 00 00000012 01 00000004 6005 00006008".replace(" ", "")))
        self.assertEqual(sent[2], bytes.fromhex("09 00 00 00000012 01 00000004 6006 00000003".replace(" ", "")))
        with self.assertRaises(ValueError):
            c.safeload({"data": 1, "address": 2, "num_lower": 3, "settle_s": 0}, 10, [0] * 6)

    def test_meters(self):
        # plant a level in the mock: mean square 0.01 = -20 dB
        Env.mixer.dsp.write_words(self.names["Level1.rms"], [0.01])
        code, m = http("GET", "/api/meters")
        self.assertEqual(code, 200)
        self.assertTrue(m["connected"])
        lvl = [x for x in m["meters"] if x["name"] == "Level1.rms"][0]
        self.assertEqual(lvl["label"], "Level1")
        self.assertAlmostEqual(lvl["db"], -20.0, places=4)
        self.assertEqual(m["asrc_lock"], 0)             # mock registers read 0
        pre, post = Env.mixer.resolve_gr()
        if pre and post:
            Env.mixer.dsp.write_words(self.names[pre], [0.1])      # -10 dB before
            Env.mixer.dsp.write_words(self.names[post], [0.01])    # -20 dB after -> 10 dB reduction
            _, m = http("GET", "/api/meters")
            self.assertAlmostEqual(m["gain_reduction_db"], -10.0, places=4)
            labels = {x["name"]: x["label"] for x in m["meters"]}
            self.assertEqual(labels[pre], "Master R")
            self.assertEqual(labels[post], "Master R post-comp")
            Env.mixer.dsp.write_words(self.names[post], [0.0])
            _, m = http("GET", "/api/meters")
            self.assertIsNone(m["gain_reduction_db"])              # silence: no GR reading
        self.assertEqual(len(m["asrc_bits"]), 8)
        self.assertEqual(m["pll_lock"], 0)

    def test_reload_and_apply(self):
        code, d = http("POST", "/api/reload", {})
        self.assertEqual(code, 200)
        self.assertEqual(d["count"], len(self.names))
        code, r = http("POST", "/api/apply", {})
        self.assertEqual(code, 200, r)
        self.assertEqual(r["errors"], [])
        self.assertGreaterEqual(r["writes"], 16 * 3 + 3 * 5)

    def test_dsp_unreachable(self):
        m = srv.build("127.0.0.1:1", Env.params_path, srv.DEFAULT_MAPPING, None)
        res = m.meters()
        self.assertFalse(res["connected"])
        self.assertIn("unreachable", res["error"])
        with self.assertRaises(srv.DspError):
            m.set_name("ASRCInwithGainAlg2.gain0", 1.0)

    def test_state_persists(self):
        http("POST", "/api/set", {"control": "name", "channel": 0, "value": "Kick"})
        http("POST", "/api/set", {"control": "pan", "channel": 0, "value": -0.5})
        with open(os.path.join(Env.tmp, "state.json"), encoding="utf-8") as fh:
            saved = json.load(fh)
        self.assertEqual(saved["channels"][0]["name"], "Kick")
        self.assertEqual(saved["channels"][0]["pan"], -0.5)
        m2 = srv.Mixer(srv.TcpiClient("127.0.0.1", MOCK_PORT), srv.ParamMap(Env.params_path), srv.load_mapping(srv.DEFAULT_MAPPING),
                       os.path.join(Env.tmp, "state.json"))
        self.assertEqual(m2.state["channels"][0]["name"], "Kick")
        m2.dsp.close()


if __name__ == "__main__":
    Env.start()
    try:
        unittest.main(verbosity=2, exit=False)
    finally:
        Env.stop()
