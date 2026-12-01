#!/usr/bin/env python3
"""Read the MIXER build's status packets from the Mojo and print them, or send
coefficient writes. See fpga/PROTOCOL.md.

    mojo_status.py [-p /dev/ttyACM2] [-n packets]
    mojo_status.py write 0x000 2.0            # gin[0] = +6 dB
    mojo_status.py write 0x011 0.5 0.5        # gl[1], gl[2]

Uses web/fpga_client.py for the parsing so both sides agree.
"""
import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "web"))
from fpga_client import FpgaClient, DspError  # noqa: E402

METER_NAMES = [f"ch{i}" for i in range(16)] + ["outL", "outR", "gain", "env"]


def dbfs(v):
    return 20 * math.log10(v / (1 << 24)) if v else -120.0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-p", "--port", default="/dev/ttyACM2")
    ap.add_argument("-n", "--packets", type=int, default=5)
    ap.add_argument("cmd", nargs="*", help="write ADDR VALUE [VALUE...]")
    a = ap.parse_args()
    c = FpgaClient(a.port)
    try:
        if a.cmd and a.cmd[0] == "write":
            addr = int(a.cmd[1], 0)
            vals = [float(x) for x in a.cmd[2:]]
            c.write_words(addr, vals)
            print(f"wrote {len(vals)} word(s) at 0x{addr:03X}")
            time.sleep(0.1)
        last = None
        t0 = time.time()
        seen = 0
        while seen < a.packets and time.time() - t0 < 5 + a.packets:
            st = c.status
            if st is None or st is last:
                time.sleep(0.01)
                continue
            last = st
            seen += 1
            f0, f1 = st["flags0"], st["flags1"]
            m = st["meters"]
            print(f"--- seq {st['seq']} wr_count {st['wr_count']}  rx0 {f0 & 1} rx1 {f0 >> 1 & 1} i2s_lock {f0 >> 2 & 1} "
                  f"signal {f0 >> 3 & 1}/{f0 >> 4 & 1} seq_err {f0 >> 5 & 1}/{f0 >> 6 & 1} ref_lane {f0 >> 7} "
                  f"par_err {f1 & 1}/{f1 >> 1 & 1} overrun {f1 >> 2 & 1}")
            cn = st["counters"]
            print(f"    lane0 err/sf/groups {cn[0]}/{cn[1]}/{cn[2]}   lane1 {cn[3]}/{cn[4]}/{cn[5]}")
            print("    in  : " + " ".join(f"{dbfs(v):6.1f}" for v in m[:8]))
            print("          " + " ".join(f"{dbfs(v):6.1f}" for v in m[8:16]))
            g = m[18] / (1 << 24)
            print(f"    out : L {dbfs(m[16]):6.1f}  R {dbfs(m[17]):6.1f} dBFS   comp gain {20 * math.log10(g) if g > 0 else -120:6.1f} dB"
                  f"   detector {10 * math.log10(m[19] / (1 << 24)) if m[19] else -120:6.1f} dB")
        if seen == 0:
            print("no status packets. MIXER bitstream loaded? (make MODE=mixer flash)", file=sys.stderr)
            sys.exit(1)
    except DspError as exc:
        sys.exit(str(exc))
    finally:
        c.close()


if __name__ == "__main__":
    main()
