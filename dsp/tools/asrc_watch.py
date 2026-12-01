#!/usr/bin/env python3
"""Poll the ADAU1466 ASRC lock register through a running tcpi_server (port 8086)
and print every change. Handy while fixing TDM wiring.

    asrc_watch.py [seconds]
"""
import socket, struct, sys, time

def main():
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 300
    s = socket.create_connection(("127.0.0.1", 8086))
    def rd(addr, n=2):
        s.sendall(struct.pack(">BIBIHH", 0x0A, 14, 1, n, addr, 0))
        r = s.recv(14 + n)
        return int.from_bytes(r[14:14 + n], "big")
    t0 = time.time(); last = None
    while time.time() - t0 < secs:
        lock = rd(0xF580)
        if lock != last:
            locked = [i for i in range(8) if lock >> i & 1]
            print(f"{time.time()-t0:6.1f}s ASRC_LOCK={lock:#06x} locked={locked}  (0-3 = serial in 0 / lane 0, 4-7 = serial in 1 / lane 1)", flush=True)
            last = lock
        time.sleep(0.5)

if __name__ == "__main__":
    main()
