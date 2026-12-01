#!/usr/bin/env python3
"""SigmaStudio TCPIP channel -> Analog Devices USBi -> ADAU1466, on Linux.

SigmaStudio (under Wine) cannot reach the USBi, because that needs Cypress's
Windows kernel driver. Its TCPIP communication channel sends the very same
register reads and writes over a socket instead, so this server receives
them and forwards them to the USBi over libusb.

In SigmaStudio: Hardware Configuration tab, drag in a "TCPIP" block instead
of "USBi", set address 127.0.0.1 and port 8086, connect it to the ADAU1466.

Wire format (big endian, several messages may share a TCP segment):

    0x09 WRITE                  0x0A READ REQUEST       0x0B READ RESPONSE
     [0]    0x09                 [0]    0x0A             [0]    0x0B
     [1]    safeload flag        [1..2] totalLen         [1..2] totalLen (= 9 + n)
     [2]    reserved             [3]    chipAddr         [3]    chipAddr
     [3..4] totalLen             [4..5] dataLen          [4..5] dataLen
     [5]    chipAddr             [6..7] address          [6..7] address
     [6..7] dataLen                                      [8]    0x01 = ok
     [8..9] address                                      [9..]  data
     [10..] payload

SigmaStudio's ADAU145x/146x TCPIP blocks use a widened variant of the same
frames: 32-bit totalLen and dataLen fields (write header 14 bytes, read
request 14 bytes with two trailing bytes, read response header 14 bytes
with success at [12]). The server detects the variant from the first frame.

The ADAU146x implements safeload in software (writes to the data_SafeLoad
parameters), so the safeload flag needs no special handling here; every
message is a plain block write/read with a 16-bit subaddress, exactly what
the USBi's 0xB2 / 0xB3+0xB4 vendor requests carry.

Driver: tools/usbi.py from https://github.com/wwolandaz/m1-drv-public

    git clone https://github.com/wwolandaz/m1-drv-public ~/src/m1-drv-public
    python3 tcpi_server.py --driver ~/src/m1-drv-public/tools          # I2C 0x38
    python3 tcpi_server.py --driver ~/src/m1-drv-public/tools --spi    # SPI
    python3 tcpi_server.py --serial /dev/ttyACM0                       # Teensy bridge (dsp/teensy_bridge)

Needs python-pyusb and access to the USB device (udev rule for 0456:7031).
"""
from __future__ import annotations

import argparse
import socketserver
import struct
import sys
import time

CTRL_WRITE = 0x09
CTRL_READ_REQ = 0x0A
CTRL_READ_RESP = 0x0B

# ADAU1452/1466 address map: memories are 32-bit words, registers 16-bit.
# A USBi transfer must restart on a word boundary because the chip
# auto-increments the subaddress per word, not per byte.
REGIONS = (
    (0x0000, 0x4FFF, "DM0", 4),
    (0x6000, 0xAFFF, "DM1", 4),
    (0xC000, 0xDFFF, "PM", 4),
    (0xF000, 0xFFFF, "REG", 2),
)
USBI_MAX_WRITE = 64      # payload bytes per 0xB2 (incl. the 2 address bytes)
USBI_MAX_READ = 32       # per 0xB4; more wedges the dongle's 8051

# interesting registers for the log
REG_NAMES = {
    0xF000: "PLL_CTRL0", 0xF001: "PLL_CTRL1", 0xF003: "PLL_ENABLE", 0xF004: "PLL_LOCK",
    0xF400: "START_PULSE", 0xF401: "START_CORE", 0xF402: "HIBERNATE", 0xF403: "KILL_CORE",
    0xF404: "START_ADDRESS", 0xF405: "CORE_STATUS", 0xF890: "PANIC_FLAG",
}


def region(addr: int):
    for lo, hi, name, size in REGIONS:
        if lo <= addr <= hi:
            return name, size
    return "?", 2


def chunks(addr: int, data: bytes, max_bytes: int):
    """Yield (addr, bytes) pieces that fit one USBi transfer, word aligned."""
    pos = 0
    while pos < len(data):
        name, size = region(addr)
        n = max(size, (max_bytes // size) * size)
        n = min(n, len(data) - pos)
        yield addr, data[pos:pos + n]
        addr += max(1, n // size)
        pos += n


class USBiBackend:
    def __init__(self, usbi, dev, chip: int, fmt: int):
        self.usbi, self.dev, self.chip, self.fmt = usbi, dev, chip, fmt

    def resolve(self, chip_field: int) -> int:
        # SigmaStudio sends 0x01 for "the DSP" on some channels, the 8-bit
        # I2C address (0x70 for 7-bit 0x38) on others. Both mean our chip.
        if chip_field in (0x00, 0x01) or self.fmt == 1:
            return self.chip
        if chip_field >= 0x80 or (chip_field & 1) == 0 and chip_field >= 0x10:
            return (chip_field >> 1) & 0x7F
        return chip_field

    def write(self, chip_field: int, addr: int, data: bytes) -> None:
        chip = self.resolve(chip_field)
        for a, d in chunks(addr, data, USBI_MAX_WRITE - 2):
            self.usbi.write_bytes(self.dev, chip, a, d, fmt=self.fmt)

    def read(self, chip_field: int, addr: int, length: int) -> bytes:
        chip = self.resolve(chip_field)
        out = b""
        for a, d in chunks(addr, bytes(length), USBI_MAX_READ):
            out += self.usbi.read_bytes(self.dev, chip, a, len(d), fmt=self.fmt)
        return out


class TeensyBackend:
    """Teensy 4 running dsp/teensy_bridge (USB serial <-> I2C master)."""

    def __init__(self, port: str, chip: int, spi: bool = False):
        import serial  # pyserial
        self.ser = serial.Serial(port, 115200, timeout=3)
        self.chip = chip
        self.ser.reset_input_buffer()
        self.ser.write(b"P")
        if self.ser.read(2) != b"p\x01":
            raise RuntimeError(f"no bridge firmware answering on {port}")
        self.ser.write(b"M" + bytes([1 if spi else 0]))
        if self.ser.read(2) != b"m" + bytes([1 if spi else 0]):
            raise RuntimeError("bridge did not switch mode")

    def _resolve(self, chip_field: int) -> int:
        if chip_field in (0x00, 0x01):
            return self.chip
        if chip_field >= 0x80 or (chip_field & 1) == 0 and chip_field >= 0x10:
            return (chip_field >> 1) & 0x7F
        return chip_field

    def _exact(self, n: int) -> bytes:
        d = self.ser.read(n)
        if len(d) != n:
            raise RuntimeError(f"bridge timeout ({len(d)}/{n} bytes)")
        return d

    def write(self, chip_field: int, addr: int, data: bytes) -> None:
        chip = self._resolve(chip_field)
        for a, d in chunks(addr, data, 4092):
            self.ser.write(b"W" + struct.pack(">BHH", chip, a, len(d)) + d)
            r = self._exact(2)
            if r[0:1] != b"w" or r[1]:
                raise RuntimeError(f"I2C write failed, status {r[1] if len(r) > 1 else '?'}")

    def read(self, chip_field: int, addr: int, length: int) -> bytes:
        chip = self._resolve(chip_field)
        out = b""
        for a, d in chunks(addr, bytes(length), 4092):
            self.ser.write(b"R" + struct.pack(">BHH", chip, a, len(d)))
            r = self._exact(2 + len(d))
            if r[0:1] != b"r" or r[1]:
                raise RuntimeError(f"I2C read failed, status {r[1]}")
            out += r[2:]
        return out

    def scan(self) -> list:
        self.ser.write(b"S")
        r = self._exact(2)
        return list(self._exact(r[1]))


class MockBackend:
    """No hardware: remembers writes, answers reads with what was written."""

    def __init__(self):
        self.mem = {}

    def write(self, chip, addr, data):
        for i, b in enumerate(data):
            self.mem[addr * 4 + i] = b

    def read(self, chip, addr, length):
        return bytes(self.mem.get(addr * 4 + i, 0) for i in range(length))


class Handler(socketserver.BaseRequestHandler):
    backend = None
    verbose = False
    v2 = False          # protocol variant, detected from the first message

    def handle(self):
        print(f"-- SigmaStudio connected from {self.client_address[0]}", flush=True)
        buf = b""
        nwrites = nbytes = 0
        t0 = time.time()
        try:
            while True:
                chunk = self.request.recv(65536)
                if not chunk:
                    break
                buf += chunk
                if self.verbose:
                    print(f"<- {len(chunk)} bytes: {chunk[:48].hex()}", flush=True)
                while buf:
                    kind = buf[0]
                    if kind == CTRL_WRITE:
                        # v1 (ADAU1701 era): 09 sl rr LL LL chip DL DL AA AA data   (10-byte header)
                        # v2 (ADAU145x/146x): 09 sl rr LL LL LL LL chip DL DL DL DL AA AA data (14-byte header)
                        if len(buf) < 14:
                            break
                        v2 = self.v2 or (buf[3] == 0 and buf[4] == 0)
                        if v2:
                            _, safeload, _, total, chip, dlen, addr = struct.unpack_from(">BBBIBIH", buf, 0)
                            hdr = 14
                            self.v2 = True
                        else:
                            _, safeload, _, total, chip, dlen, addr = struct.unpack_from(">BBBHBHH", buf, 0)
                            hdr = 10
                        if total < hdr:
                            total = hdr + dlen
                        if len(buf) < total:
                            break
                        payload = buf[hdr:total]
                        buf = buf[total:]
                        nwrites += 1
                        nbytes += len(payload)
                        self.log("W", chip, addr, payload, safeload)
                        try:
                            self.backend.write(chip, addr, payload)
                        except Exception as exc:  # noqa: BLE001
                            print(f"!! write 0x{addr:04X} x{len(payload)} failed: {exc}", flush=True)
                    elif kind == CTRL_READ_REQ:
                        # v1: 0A LL LL chip DL DL AA AA (8)   v2: 0A LL LL LL LL chip DL DL DL DL AA AA xx xx (14)
                        if len(buf) < 8:
                            break
                        v2 = self.v2 or (buf[1] == 0 and buf[2] == 0 and buf[3] == 0 and buf[4] == 14)
                        if v2:
                            if len(buf) < 14:
                                break
                            _, total, chip, dlen, addr = struct.unpack_from(">BIBIH", buf, 0)
                            buf = buf[max(total, 14):]
                            self.v2 = True
                        else:
                            _, total, chip, dlen, addr = struct.unpack_from(">BHBHH", buf, 0)
                            buf = buf[max(total, 8):]
                        try:
                            data = self.backend.read(chip, addr, dlen)
                            ok = 1
                        except Exception as exc:  # noqa: BLE001
                            print(f"!! read 0x{addr:04X} x{dlen} failed: {exc}", flush=True)
                            data, ok = bytes(dlen), 0
                        self.log("R", chip, addr, data, 0)
                        if v2:
                            resp = struct.pack(">BIBIHBB", CTRL_READ_RESP, 14 + len(data), chip, len(data), addr, ok, 0) + data
                        else:
                            resp = struct.pack(">BHBHHB", CTRL_READ_RESP, 9 + len(data), chip, len(data), addr, ok) + data
                        self.request.sendall(resp)
                    else:
                        print(f"!! unknown message type 0x{kind:02X}, dropping {len(buf)} bytes: {buf[:48].hex()}", flush=True)
                        buf = b""
        finally:
            dt = time.time() - t0
            print(f"-- disconnected: {nwrites} writes, {nbytes} bytes in {dt:.1f} s", flush=True)

    def log(self, op, chip, addr, data, safeload):
        name, _ = region(addr)
        reg = REG_NAMES.get(addr)
        if self.verbose or reg or len(data) <= 8:
            tag = f" {reg}" if reg else ""
            sl = " safeload" if safeload else ""
            shown = data[:16].hex() + ("..." if len(data) > 16 else "")
            print(f"{op} chip=0x{chip:02X} 0x{addr:04X} {name}{tag} x{len(data)}{sl}: {shown}", flush=True)
        elif op == "W":
            print(f"W 0x{addr:04X} {name} x{len(data)}", flush=True)


class Server(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--driver", help="directory containing usbi.py (m1-drv-public/tools)")
    ap.add_argument("--port", type=int, default=8086)
    ap.add_argument("--bind", default="127.0.0.1")
    ap.add_argument("--spi", action="store_true", help="talk SPI to the DSP (3 dummy writes switch it over)")
    ap.add_argument("--i2c-addr", type=lambda x: int(x, 0), default=0x38, help="7-bit I2C address (default 0x38)")
    ap.add_argument("--serial", metavar="PORT", help="use a Teensy running dsp/teensy_bridge on this serial port instead of the USBi")
    ap.add_argument("--mock", action="store_true", help="no hardware, just log the traffic")
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args()

    if args.mock:
        Handler.backend = MockBackend()
        print("mock backend, nothing is sent to hardware")
    elif args.serial:
        be = TeensyBackend(args.serial, args.i2c_addr, spi=args.spi)
        if args.spi:
            print(f"Teensy bridge on {args.serial}, SPI mode 3")
        else:
            hits = be.scan()
            print(f"Teensy bridge on {args.serial}, I2C devices: {[hex(h) for h in hits] or 'none'}")
        try:
            pll = be.read(0x01, 0xF004, 2)
            print(f"ADAU1466 at 0x{args.i2c_addr:02X} answers: PLL_LOCK = 0x{pll.hex()}")
        except Exception as exc:  # noqa: BLE001
            print(f"warning: DSP did not answer at I2C 0x{args.i2c_addr:02X}: {exc}")
        Handler.backend = be
    else:
        if not args.driver:
            ap.error("--driver is required (or --mock)")
        sys.path.insert(0, args.driver)
        import usbi  # noqa: E402

        dev = usbi.find_device(lock=True)
        print(f"USBi {dev.idVendor:04x}:{dev.idProduct:04x}, firmware running: {usbi.is_running(dev)}, ping {usbi.ping(dev).hex()}")
        fmt = usbi.FORMAT_SPI if args.spi else usbi.FORMAT_I2C
        chip = 0 if args.spi else args.i2c_addr
        if args.spi:
            for _ in range(3):
                usbi.write_bytes(dev, 0, 0xF890, b"\x00\x00", fmt=fmt, wait=False)
        try:
            pll = usbi.read_bytes(dev, chip, 0xF004, 2, fmt=fmt)
            print(f"ADAU1466 answers: PLL_LOCK = 0x{pll.hex()}")
        except Exception as exc:  # noqa: BLE001
            print(f"warning: DSP did not answer at {'SPI' if args.spi else f'I2C 0x{chip:02X}'}: {exc}")
        Handler.backend = USBiBackend(usbi, dev, chip, fmt)
    Handler.verbose = args.verbose

    with Server((args.bind, args.port), Handler) as srv:
        print(f"listening on {args.bind}:{args.port}  (SigmaStudio: TCPIP block, same address/port)", flush=True)
        try:
            srv.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
