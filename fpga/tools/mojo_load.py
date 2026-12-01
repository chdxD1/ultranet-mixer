#!/usr/bin/env python3
"""Load a bitstream into a Mojo V3 over its USB serial port.

Same wire protocol as Embedded Micro's Java Mojo Loader:
  'R'  load into the FPGA only (lost at power off)
  'F'  write to flash, then load from flash
  'V'  write to flash, verify, then load from flash
  'E'  erase flash

    mojo_load.py ultranet_top.bin                  # RAM load
    mojo_load.py --flash --verify ultranet_top.bin # persistent
    mojo_load.py --erase
"""
import argparse
import sys
import time

import serial


def reset_mojo(port):
    port.dtr = False
    time.sleep(0.005)
    for _ in range(5):
        port.dtr = False
        time.sleep(0.005)
        port.dtr = True
        time.sleep(0.005)
    time.sleep(0.3)
    # drain whatever the running FPGA design was streaming through the bridge
    port.timeout = 0.2
    while port.read(4096):
        pass
    port.timeout = 5


def expect(port, want, what):
    got = port.read(1)
    if got != want:
        sys.exit(f"error: {what}: expected {want!r}, got {got!r}")


def handshake(port, cmd):
    """Send the mode byte and wait for 'R'; retry once if stale bytes got in the way."""
    for attempt in range(3):
        port.write(cmd)
        got = port.read(1)
        if got == b"R":
            return
        port.timeout = 0.2
        while port.read(4096):
            pass
        port.timeout = 5
        reset_mojo(port)
    sys.exit(f"error: handshake: Mojo did not answer 'R' (last reply {got!r})")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bin", nargs="?", help=".bin bitstream from ISE (bitgen -g Binary:Yes)")
    ap.add_argument("-p", "--port", default="/dev/ttyACM2")
    ap.add_argument("--flash", action="store_true", help="write to flash instead of RAM")
    ap.add_argument("--verify", action="store_true", help="verify after flashing")
    ap.add_argument("--erase", action="store_true", help="erase the flash and exit")
    args = ap.parse_args()

    port = serial.Serial(args.port, 115200, timeout=5)
    reset_mojo(port)

    if args.erase:
        port.write(b"E")
        expect(port, b"D", "erase")
        print("flash erased")
        return

    if not args.bin:
        ap.error("bitstream file required")
    with open(args.bin, "rb") as f:
        data = f.read()

    if args.flash:
        handshake(port, b"V" if args.verify else b"F")
    else:
        handshake(port, b"R")

    port.write(len(data).to_bytes(4, "little"))
    expect(port, b"O", "length ack")

    print(f"sending {len(data)} bytes...")
    chunk = 1024
    for i in range(0, len(data), chunk):
        port.write(data[i:i + chunk])
    expect(port, b"D", "transfer")

    if args.flash and args.verify:
        print("verifying...")
        port.write(b"S")
        hdr = port.read(1)
        if hdr != b"\xaa":
            sys.exit(f"error: flash start byte {hdr!r}")
        size = int.from_bytes(port.read(4), "little")
        if size != len(data) + 5:
            sys.exit(f"error: flash size {size}, expected {len(data) + 5}")
        # the AVR streams the flash back at 115200 baud: ~10 KB/s
        back = b""
        while len(back) < len(data):
            chunk = port.read(len(data) - len(back))
            if not chunk:
                break
            back += chunk
        if back != data:
            n = next(i for i in range(len(data)) if i >= len(back) or back[i] != data[i])
            sys.exit(f"error: verify mismatch at byte {n}")
        print("verify ok")

    if args.flash:
        port.write(b"L")
        expect(port, b"D", "load from flash")
        print("flashed and loaded")
    else:
        print("loaded into FPGA")


if __name__ == "__main__":
    main()
