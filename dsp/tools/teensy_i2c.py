#!/usr/bin/env python3
"""CLI for the Teensy I2C bridge (dsp/teensy_bridge).

    teensy_i2c.py -p /dev/ttyACM3 ping
    teensy_i2c.py -p /dev/ttyACM3 scan [--watch SECONDS]
    teensy_i2c.py -p /dev/ttyACM3 volt          # idle SDA/SCL voltage, Teensy pull-ups off
    teensy_i2c.py -p /dev/ttyACM3 clear         # 9-clock bus recovery
    teensy_i2c.py -p /dev/ttyACM3 mode spi|i2c  # switch the bridge (spi sends the 3 SS pulses)
    teensy_i2c.py -p /dev/ttyACM3 read 0x38 0xF000 2
    teensy_i2c.py -p /dev/ttyACM3 write 0x38 0x0000 12345678
"""
import argparse
import struct
import sys
import time

import serial


class Bridge:
    def __init__(self, port):
        self.s = serial.Serial(port, 115200, timeout=3)
        time.sleep(0.2)
        self.s.reset_input_buffer()
        if self.cmd(b"P", 2) != b"p\x01":
            sys.exit(f"no bridge firmware on {port}")

    def cmd(self, b, n):
        self.s.write(b)
        r = self.s.read(n)
        if len(r) != n:
            sys.exit(f"bridge timeout ({len(r)}/{n} bytes)")
        return r

    def scan(self):
        r = self.cmd(b"S", 2)
        return list(self.s.read(r[1]))

    def volt(self):
        r = self.cmd(b"V", 5)
        return int.from_bytes(r[1:3], "big"), int.from_bytes(r[3:5], "big")

    def read(self, chip, addr, n):
        r = self.cmd(b"R" + struct.pack(">BHH", chip, addr, n), 2 + n)
        return r[1], r[2:]

    def write(self, chip, addr, data):
        r = self.cmd(b"W" + struct.pack(">BHH", chip, addr, len(data)) + data, 2)
        return r[1]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-p", "--port", default="/dev/ttyACM3")
    ap.add_argument("--watch", type=float, default=0, help="scan: repeat for this many seconds")
    ap.add_argument("op", choices=["ping", "scan", "volt", "clear", "mode", "read", "write"])
    ap.add_argument("args", nargs="*")
    a = ap.parse_args()
    b = Bridge(a.port)
    h = lambda x: int(x, 0)  # noqa: E731

    if a.op == "ping":
        print("bridge ok")
    elif a.op == "scan":
        t0 = time.time()
        last = None
        while True:
            hits = [f"0x{x:02X}" for x in b.scan()]
            if hits != last or not a.watch:
                print(f"{time.time() - t0:6.1f}s  devices: {hits or 'none'}", flush=True)
                last = hits
            if time.time() - t0 >= a.watch:
                break
            time.sleep(0.5)
    elif a.op == "volt":
        sda, scl = b.volt()
        print(f"idle SDA {sda} mV, SCL {scl} mV (board pull-ups: ~3300 expected)")
    elif a.op == "clear":
        b.cmd(b"C", 1)
        print("bus cleared")
    elif a.op == "mode":
        m = 1 if a.args and a.args[0].lower() == "spi" else 0
        r = b.cmd(b"M" + bytes([m]), 2)
        print("bridge mode:", "SPI" if r[1] else "I2C")
    elif a.op == "read":
        chip, addr, n = h(a.args[0]), h(a.args[1]), int(a.args[2]) if len(a.args) > 2 else 2
        st, d = b.read(chip, addr, n)
        print(f"status {st}: {d.hex()}")
    elif a.op == "write":
        chip, addr, data = h(a.args[0]), h(a.args[1]), bytes.fromhex(a.args[2])
        print(f"status {b.write(chip, addr, data)}")


if __name__ == "__main__":
    main()
