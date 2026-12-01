#!/usr/bin/env python3
"""Serial client for the Mojo FPGA mixer, see fpga/PROTOCOL.md.

Duck-type compatible with server.TcpiClient (write_words / read_words /
read_reg / safeload / connected / close / last_error), so server.Mixer can
drive the FPGA build instead of the ADAU1466 without knowing the difference.

    Host -> FPGA   C3 AH AL D3 D2 D1 D0 CK      one 8.24 word per frame
    FPGA -> host   A5 5A 02 ... (100 bytes)     status packet every 21 ms

There is no readback: coefficient reads return the last value written (or
the power-up default from PROTOCOL.md), meter reads come from the latest
status packet, and a few pseudo registers (>= 0xF000) expose the lock bits.

Standard library only; pyserial is imported lazily and only needed when a
real port path is given (the tests pass an in-memory fake instead).
"""
from __future__ import annotations

import math
import struct
import threading
import time

BAUD = 500000
SYNC = b"\xa5\x5a"
STATUS_LEN = 100
STATUS_VERSION = 2
COEF_WORDS = 0x200          # 0x000..0x1FF: writable coefficient RAM
STAGE_BASE = 0x080          # staging buffer for atomic updates (safeload)
STAGE_WORDS = 32
COMMIT_ADDR = 0x0A0         # write {count << 16 | target} here to apply the staged words
METER_BASE = 0x200          # 0x200..0x213: the 20 status meters, read only
METER_COUNT = 20
REG_BASE = 0xF000           # pseudo registers, see FpgaClient.read_reg
REG_COUNTER_BASE = 0xF010   # 0xF010..0xF015: the six u16 lane counters
STALE_S = 1.0               # no status packet for this long -> meter/register reads fail
CORE_FRESH_S = 0.5          # register 0xF002 reads 1 while the last packet is younger than this
READ_CHUNK = 256
READ_TIMEOUT_S = 0.03
REOPEN_S = 1.0


class DspError(Exception):
    """A write to or read from the DSP / FPGA failed. server.py re-exports this."""


# --------------------------------------------------------------------------- numerics

def to_fixed(x: float) -> int:
    """8.24 two's complement, clamped to the 32-bit range, as an unsigned int (same as server.to_fixed)."""
    v = int(round(x * (1 << 24)))
    v = max(-(1 << 31), min((1 << 31) - 1, v))
    return v & 0xFFFFFFFF


def from_fixed(word: int) -> float:
    word &= 0xFFFFFFFF
    if word & 0x80000000:
        word -= 1 << 32
    return word / (1 << 24)


def frame(addr: int, value: float) -> bytes:
    """One coefficient write frame: C3 AH AL D3 D2 D1 D0 CK, CK = xor of the six payload bytes."""
    if not 0 <= int(addr) < COEF_WORDS:
        raise DspError(f"address 0x{int(addr):04X} is not writable (coefficients are 0x000..0x1FF)")
    body = struct.pack(">HI", int(addr), to_fixed(value))
    ck = 0
    for b in body:
        ck ^= b
    return b"\xc3" + body + bytes([ck])


def frame_raw(addr: int, raw: int) -> bytes:
    """Write frame with a raw 32-bit payload (used for the commit word)."""
    if not 0 <= int(addr) < COEF_WORDS:
        raise DspError(f"address 0x{int(addr):04X} is not writable (coefficients are 0x000..0x1FF)")
    body = struct.pack(">HI", int(addr), int(raw) & 0xFFFFFFFF)
    ck = 0
    for b in body:
        ck ^= b
    return b"\xc3" + body + bytes([ck])


def decode_frames(data: bytes) -> list:
    """Inverse of frame() for a byte string of back-to-back frames: [(addr, raw_word), ...].
    Frames with a bad lead byte or checksum are skipped the way the FPGA parser skips them."""
    out = []
    i = 0
    while i + 8 <= len(data):
        if data[i] != 0xC3:
            i += 1
            continue
        body = data[i + 1:i + 7]
        ck = 0
        for b in body:
            ck ^= b
        if ck == data[i + 7]:
            addr, raw = struct.unpack(">HI", body)
            out.append((addr, raw))
        i += 8
    return out


def default_coef(addr: int) -> float:
    """Power-up value of a coefficient word (PROTOCOL.md coefficient map)."""
    if 0x000 <= addr < 0x010:                       # gin[i]
        return 1.0
    if 0x010 <= addr < 0x020:                       # gl[i]: even channels left
        return 1.0 if (addr - 0x010) % 2 == 0 else 0.0
    if 0x020 <= addr < 0x030:                       # gr[i]: odd channels right
        return 1.0 if (addr - 0x020) % 2 == 1 else 0.0
    if 0x040 <= addr < 0x040 + 4 * 5:               # eq[b].{B0,B1,B2,A1,A2}: B0 = 1
        return 1.0 if (addr - 0x040) % 5 == 0 else 0.0
    if addr == 0x060:                               # comp.att
        return 0.01
    if addr == 0x061:                               # comp.rel
        return 0.0002
    if addr in (0x062, 0x063):                      # comp.gatt / comp.grel
        return 0.01
    if addr == 0x0FE:                               # engine constant -1.0
        return -1.0
    if addr == 0x0FF:                               # engine constant 1.0
        return 1.0
    if 0x100 <= addr < 0x200:                       # comp.table[idx]
        return 1.0
    return 0.0


def comp_levels() -> list:
    """Detector level (dB, mean square) at the centre of each of the 256 compressor buckets:
    idx = 8 p + m, ms = 2^(p - 24) * (1 + (m + 0.5) / 8), level = 10 log10(ms)."""
    out = []
    for idx in range(256):
        p, m = divmod(idx, 8)
        ms = 2.0 ** (p - 24) * (1.0 + (m + 0.5) / 8.0)
        out.append(10.0 * math.log10(ms))
    return out


def tau_to_coef(tau_s: float, fs: float = 48000.0) -> float:
    """One-pole coefficient for a time constant in seconds: 1 - exp(-1 / (tau fs))."""
    tau_s = float(tau_s)
    if tau_s <= 0:
        return 1.0
    return 1.0 - math.exp(-1.0 / (tau_s * float(fs)))


def parse_status(pkt: bytes) -> dict:
    """Decode one 100-byte version-2 status packet (sync already checked by the caller)."""
    if len(pkt) != STATUS_LEN:
        raise ValueError(f"status packet has {len(pkt)} bytes, expected {STATUS_LEN}")
    version, seq, wr_count, flags0, flags1 = struct.unpack_from(">BBBBB", pkt, 2)
    if version != STATUS_VERSION:
        raise ValueError(f"status packet version {version}, expected {STATUS_VERSION}")
    counters = list(struct.unpack_from(">6H", pkt, 8))
    meters = list(struct.unpack_from(">20I", pkt, 20))
    return {"version": version, "seq": seq, "wr_count": wr_count, "flags0": flags0, "flags1": flags1,
            "counters": counters, "meters": meters, "t": time.monotonic()}


def lock_word(flags0: int) -> int:
    """Register 0xF000: lane 0 lock fills bits 0..3, lane 1 lock bits 4..7 (the UI's 8 ASRC LEDs)."""
    return (0x0F if flags0 & 0x01 else 0) | (0xF0 if flags0 & 0x02 else 0)


# --------------------------------------------------------------------------- client

class FpgaClient:
    """Serial link to the Mojo mixer; thread safe.

    `port` is a device path (opened with pyserial at `baud`, DTR held low so the
    AVR bridge does not drop into its bootloader) or an already open file-like
    object with read(n) -> bytes (returning early on its own timeout), write(b)
    and close(). A daemon thread keeps the newest status packet.
    """

    def __init__(self, port, baud: int = BAUD, read_timeout: float = READ_TIMEOUT_S):
        self.path = port if isinstance(port, str) else None
        self.baud = int(baud)
        self.read_timeout = float(read_timeout)
        self.lock = threading.RLock()
        self.shadow: dict = {}             # addr -> last value written (quantised to 8.24)
        self.last_error = None
        self.status = None                 # newest parsed status packet, see parse_status()
        self.packets = 0                   # status packets accepted
        self.resyncs = 0                   # bytes skipped while hunting for a valid packet
        self.port = None
        self._stop = threading.Event()
        if self.path is None:
            self.port = port
        else:
            self._open()
        self._thread = threading.Thread(target=self._reader, name="fpga-status", daemon=True)
        self._thread.start()

    # -- port ----------------------------------------------------------------
    def _open(self) -> bool:
        try:
            import serial  # pyserial
        except ImportError as exc:
            self.last_error = "pyserial is not installed"
            raise DspError("pyserial is needed for a real FPGA port (pip install pyserial)") from exc
        try:
            port = serial.Serial(self.path, self.baud, timeout=self.read_timeout, write_timeout=1.0,
                                 dsrdtr=False, rtscts=False)
            try:
                port.dtr = False           # a DTR toggle puts the AVR into bootloader mode
            except (OSError, ValueError):
                pass
        except (OSError, ValueError) as exc:
            self.last_error = str(exc)
            return False
        with self.lock:
            self.port = port
            self.last_error = None
        return True

    @property
    def connected(self) -> bool:
        st = self.status
        return self.port is not None and st is not None and time.monotonic() - st["t"] <= STALE_S

    def close(self) -> None:
        self._stop.set()
        if self._thread.is_alive() and threading.current_thread() is not self._thread:
            self._thread.join(timeout=max(1.0, 5 * self.read_timeout))
        with self.lock:
            port, self.port = self.port, None
        if port is not None:
            try:
                port.close()
            except Exception:  # noqa: BLE001
                pass

    def _drop(self, exc) -> None:
        self.last_error = str(exc) or type(exc).__name__
        with self.lock:
            port, self.port = self.port, None
        if port is not None:
            try:
                port.close()
            except Exception:  # noqa: BLE001
                pass

    # -- status reader -------------------------------------------------------
    def _reader(self) -> None:
        buf = bytearray()
        while not self._stop.is_set():
            port = self.port
            if port is None:
                if self.path is None or self._stop.wait(REOPEN_S):
                    return                 # a fake port cannot be reopened; or shutting down
                if self._open():
                    buf.clear()
                continue
            try:
                data = port.read(READ_CHUNK)
            except Exception as exc:  # noqa: BLE001  (SerialException, OSError, ...)
                if self._stop.is_set():
                    return
                self._drop(exc)
                buf.clear()
                continue
            if not data:
                continue
            buf += data
            self._parse(buf)

    def _parse(self, buf: bytearray) -> None:
        while True:
            i = buf.find(SYNC)
            if i < 0:
                # keep a trailing A5 that may be the start of the next sync word
                self.resyncs += max(0, len(buf) - 1)
                del buf[:max(0, len(buf) - 1)]
                return
            if i:
                self.resyncs += i
                del buf[:i]
            if len(buf) < STATUS_LEN:
                return
            if buf[2] != STATUS_VERSION:
                del buf[:2]                # not a packet start: resync on the next A5 5A
                self.resyncs += 2
                continue
            st = parse_status(bytes(buf[:STATUS_LEN]))
            del buf[:STATUS_LEN]
            with self.lock:
                self.status = st
                self.packets += 1

    def _fresh_status(self) -> dict:
        st = self.status
        if st is None or time.monotonic() - st["t"] > STALE_S:
            if self.port is None and self.path is not None:
                raise DspError(f"FPGA port {self.path} not open: {self.last_error}")
            raise DspError("no status packets from the FPGA")
        return st

    def status_info(self) -> dict:
        """Newest status plus its age in seconds (None when nothing arrived yet)."""
        st = self.status
        return {"age_s": None if st is None else time.monotonic() - st["t"], "packets": self.packets,
                "resyncs": self.resyncs, "port": self.path, "error": self.last_error,
                **({k: st[k] for k in ("seq", "wr_count", "flags0", "flags1", "counters", "meters")} if st else {})}

    # -- writes --------------------------------------------------------------
    def _send(self, frames: bytes, what: str) -> None:
        with self.lock:
            port = self.port
            if port is None:
                raise DspError(f"FPGA port {self.path} not open: {self.last_error}")
            try:
                port.write(frames)
                flush = getattr(port, "flush", None)
                if flush is not None:
                    flush()
            except Exception as exc:  # noqa: BLE001
                self._drop(exc)
                raise DspError(f"{what} failed: {exc}") from exc

    def write_words(self, addr: int, values) -> None:
        values = [float(v) for v in values]
        frames = b"".join(frame(addr + i, v) for i, v in enumerate(values))   # validates the range first
        self._send(frames, f"write 0x{addr:04X}")
        for i, v in enumerate(values):
            self.shadow[addr + i] = from_fixed(to_fixed(v))

    def safeload(self, sl: dict, target_addr: int, values) -> None:
        """Atomic update of 1..32 words: stage them at STAGE_BASE, then write
        {count << 16 | target} to COMMIT; the FPGA copies them between two frames
        (PROTOCOL.md). `sl` is ignored, the addresses are fixed on the FPGA."""
        values = list(values)
        if not 1 <= len(values) <= STAGE_WORDS:
            raise ValueError(f"safeload takes 1..{STAGE_WORDS} words")
        if not 0 <= target_addr < COEF_WORDS or target_addr + len(values) > COEF_WORDS:
            raise DspError(f"safeload target 0x{target_addr:04X}+{len(values)} outside the coefficient RAM")
        frames = b"".join(frame(STAGE_BASE + i, v) for i, v in enumerate(values))
        commit = (len(values) << 16) | target_addr
        frames += frame_raw(COMMIT_ADDR, commit)
        self._send(frames, f"safeload 0x{target_addr:04X}")
        for i, v in enumerate(values):
            self.shadow[target_addr + i] = from_fixed(to_fixed(v))

    # -- reads ---------------------------------------------------------------
    def read_words(self, addr: int, n: int = 1):
        out = []
        for a in range(addr, addr + n):
            if 0 <= a < COEF_WORDS:
                with self.lock:
                    out.append(self.shadow.get(a, default_coef(a)))
            elif METER_BASE <= a < METER_BASE + METER_COUNT:
                out.append(self._fresh_status()["meters"][a - METER_BASE] / float(1 << 24))
            elif a >= REG_BASE:
                out.append(float(self.read_reg(a)))
            else:
                raise DspError(f"read 0x{a:04X}: no such address on the FPGA")
        return out

    def read_reg(self, addr: int) -> int:
        st = self._fresh_status()
        if addr == REG_BASE:
            return lock_word(st["flags0"])
        if addr == REG_BASE + 1:
            return 1 if st["flags0"] & 0x04 else 0
        if addr == REG_BASE + 2:
            return 1 if time.monotonic() - st["t"] <= CORE_FRESH_S else 0
        if addr == REG_BASE + 3:
            return st["wr_count"]
        if addr == REG_BASE + 4:
            return st["flags0"] | (st["flags1"] << 8)
        if REG_COUNTER_BASE <= addr < REG_COUNTER_BASE + 6:
            return st["counters"][addr - REG_COUNTER_BASE]
        raise DspError(f"read register 0x{addr:04X}: no such register on the FPGA")
