#!/usr/bin/env python3
"""Read the diagnostics stream from the Mojo (diag_uart.v) and print it.

    mojo_diag.py [-p /dev/ttyACM2] [-n packets]

Each packet covers 2^19 clocks at 150 MHz (3.5 ms). Prints the pulse-length
histogram in clocks between edges. At 192 kHz AES3 and 150 MHz the three
legal pulse lengths are 1 UI = 6.1, 2 UI = 12.2 and 3 UI = 18.3 clocks, and
the decoder's class boundaries sit at 3, 9, 15 and 21 clocks.
"""
import argparse
import sys
import time

import serial

SYNC = b"\xa5\x5a"
PLEN = 2 + 64 + 6 + 16 + 2


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-p", "--port", default="/dev/ttyACM2")
    ap.add_argument("-n", "--packets", type=int, default=5)
    ap.add_argument("--raw", action="store_true", help="print the raw byte count only")
    args = ap.parse_args()

    port = serial.Serial(args.port, 500000, timeout=2, dsrdtr=False, rtscts=False)
    port.dtr = False       # do not reset the AVR into loader mode
    port.reset_input_buffer()

    if args.raw:
        time.sleep(1)
        print("bytes in 1 s:", len(port.read(100000)))
        return

    buf = b""
    seen = 0
    t0 = time.time()
    while seen < args.packets and time.time() - t0 < 10:
        buf += port.read(256)
        i = buf.find(SYNC)
        if i < 0:
            buf = buf[-1:]
            continue
        if len(buf) < i + PLEN:
            continue
        pkt = buf[i:i + PLEN]
        buf = buf[i + PLEN:]
        seen += 1
        bins = [int.from_bytes(pkt[2 + 2 * k:4 + 2 * k], "big") for k in range(32)]
        errs = int.from_bytes(pkt[66:68], "big")
        sfs = int.from_bytes(pkt[68:70], "big")
        frames = int.from_bytes(pkt[70:72], "big")
        act = [int.from_bytes(pkt[72 + 2 * k:74 + 2 * k], "big") for k in range(8)]
        flags = pkt[88]
        seq = pkt[89]
        total = sum(bins) or 1
        print(f"--- packet {seq}: pulses {total}  subframes {sfs}  groups {frames}  decode errors {errs}")
        print(f"    signal {flags & 1}  rx_lock {(flags >> 1) & 1}  dpll_lock {(flags >> 2) & 1}  "
              f"seq_err {(flags >> 3) & 1}  par_err {(flags >> 4) & 1}")
        import math
        print("    peak level per TDM channel (dBFS): " +
              " ".join(f"ch{k}:{20 * math.log10(v / 65535) if v else -120:6.1f}" for k, v in enumerate(act)))
        print("    clocks  count   share")
        for k, v in enumerate(bins):
            if v:
                bar = "#" * min(60, int(60 * v / max(bins)))
                tag = "  <- 1 UI" if k in (5, 6, 7) else "  <- 2 UI" if k in (11, 12, 13) else "  <- 3 UI" if k in (17, 18, 19) else ""
                print(f"    {k:>5}  {v:>6}  {100 * v / total:5.1f}%  {bar}{tag}")
    if seen == 0:
        print("no packets received. Is the diagnostics bitstream loaded?", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
