#!/usr/bin/env python3
"""Poll the Level1 detector of dsp/sigmastudio/ultranet_mixer.dspproj (DM0 word 25 = rms,
8.24 fixed point) through a running tcpi_server and print changes.   level_watch.py [seconds]
"""
import socket, struct, sys, time
secs = float(sys.argv[1]) if len(sys.argv) > 1 else 300
s = socket.create_connection(("127.0.0.1", 8086))
def rd32(addr):
    s.sendall(struct.pack(">BIBIHH", 0x0A, 14, 1, 4, addr, 0)); r = s.recv(18)
    return int.from_bytes(r[14:18], "big", signed=True) / 2**24
t0 = time.time(); last = None
while time.time() - t0 < secs:
    rms = rd32(25)
    state = "SIGNAL" if rms > 1e-6 else "silent"
    if state != last:
        print(f"{time.time()-t0:6.1f}s {state}  rms={rms:.6f}", flush=True); last = state
    time.sleep(0.3)
