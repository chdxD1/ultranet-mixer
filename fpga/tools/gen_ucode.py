#!/usr/bin/env python3
"""Microcode generator for mixer_engine.v.

The engine is a small VLIW-ish MAC machine: one instruction per 50 MHz cycle,
one 32x32 multiplier, one accumulator, a state RAM (8.24 words), a coefficient
RAM written by the host, two 64-bit one-pole "envelope" units and a meter RAM.
This script writes the per-frame program (input gain, 16x2 mix, 2x4 biquads,
RMS compressor, output) as a ROM initialisation include, and the coefficient
RAM defaults. See fpga/PROTOCOL.md for the coefficient map.

    gen_ucode.py [--out ../src]     writes mixer_ucode.vh and coef_defaults.vh
    gen_ucode.py --list             prints the schedule

Pipeline (issue cycle n):
    n    : state RAM read addr ra, coef RAM read addr rb, WB/LDX write state, CIDX computes tidx
    n+1  : A/B operands valid; METER/MSTORE/OUT*/ENV1 act on A
    n+2  : product registered
    n+3  : accumulate (MAC) or env += product (ENV2)
    n+4  : acc / env readable
Hazards are resolved here, not in hardware (NOPs / list scheduling).
"""
from __future__ import annotations

import argparse
import os

# ---------------------------------------------------------------- encoding
OP_NOP, OP_MAC, OP_WB, OP_LDX, OP_METER, OP_MSTORE, OP_OUTL, OP_OUTR, OP_ENV1, OP_ENV2, OP_CIDX, OP_END = \
    0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 15
A_STATE, A_ONE, A_ENV0, A_ENV1, A_DIFF0, A_DIFF1 = 0, 1, 2, 3, 4, 5
B_COEF, B_SAME, B_ENV0, B_ENV1 = 0, 1, 2, 3

# state RAM map (word addresses)
S_X = 0x00            # 16 input samples
S_T = 0x10            # 16 post input-gain
S_L, S_R = 0x20, 0x21  # mix sums
S_EQ = 0x30           # per channel c: 0x30 + 0x10*c + 4*b + {X1, X2, Y1, Y2}
S_Y = 0x50            # band outputs: 0x50 + 4*c + b
S_MS, S_G, S_OL, S_OR = 0x58, 0x59, 0x5A, 0x5B

# coefficient RAM map (PROTOCOL.md)
C_GIN, C_GL, C_GR, C_EQ = 0x000, 0x010, 0x020, 0x040
C_ATT, C_REL, C_GATT, C_GREL = 0x060, 0x061, 0x062, 0x063
C_TABLE, C_MINUS_ONE, C_ONE = 0x100, 0x0FE, 0x0FF
N_BANDS = 4
ONE = 1 << 24


def enc(op, a_sel=0, b_sel=0, load=0, rb_idx=0, u=0, ra=0, rb=0) -> int:
    assert 0 <= ra < 256 and 0 <= rb < 512
    return (op & 15) | (a_sel & 7) << 4 | (b_sel & 3) << 7 | (load & 1) << 9 | (rb_idx & 1) << 10 | (u & 1) << 11 \
        | (ra & 0xFF) << 12 | (rb & 0x1FF) << 20


def dec(w: int) -> dict:
    return {"op": w & 15, "a_sel": w >> 4 & 7, "b_sel": w >> 7 & 3, "load": w >> 9 & 1, "rb_idx": w >> 10 & 1,
            "u": w >> 11 & 1, "ra": w >> 12 & 0xFF, "rb": w >> 20 & 0x1FF}


OPNAMES = {OP_NOP: "nop", OP_MAC: "mac", OP_WB: "wb", OP_LDX: "ldx", OP_METER: "meter", OP_MSTORE: "mstore",
           OP_OUTL: "outl", OP_OUTR: "outr", OP_ENV1: "env1", OP_ENV2: "env2", OP_CIDX: "cidx", OP_END: "end"}


# ---------------------------------------------------------------- scheduler
class Sched:
    """List scheduler: every emit() places the instruction in the first free
    cycle that satisfies its data hazards, and records what it produces."""

    MAC_LAT = 4      # acc / env readable at issue + 4
    WB_RD = 1        # a word written at m can be read from m + 1

    def __init__(self):
        self.slots: dict[int, int] = {}
        self.text: dict[int, str] = {}
        self.ready = {}          # state addr -> first cycle it may be read
        self.last_read = {}      # state addr -> last cycle a read was issued
        self.acc_last_mac = -10  # issue cycle of the last MAC
        self.acc_first_load_after_wb = -10
        self.wb_cycle = -10      # cycle of the last WB (acc consumer)
        self.env_ready = [0, 0]
        self.csel_ready = [0, 0]
        self.tidx_ready = 0
        self.out_l_cycle = -10
        self.last_meter_rd = {}

    def free(self, c: int) -> int:
        while c in self.slots:
            c += 1
        return c

    def place(self, c: int, word: int, text: str) -> int:
        c = self.free(c)
        self.slots[c] = word
        self.text[c] = text
        return c

    def rd_ok(self, addr) -> int:
        return self.ready.get(addr, 0)

    def note_read(self, addr, c):
        self.last_read[addr] = max(self.last_read.get(addr, -1), c)

    def wr_earliest(self, addr) -> int:
        # write-after-read: never write in the same cycle as a pending read of the address
        return self.last_read.get(addr, -1) + 1

    # -- instructions ------------------------------------------------------
    def ldx(self, idx: int, wa: int):
        c = self.place(max(0, self.wr_earliest(wa)), enc(OP_LDX, ra=wa, rb=idx), f"ldx   s[{wa:02x}] <- in[{idx}]")
        self.ready[wa] = c + self.WB_RD
        return c

    def mac(self, ra=None, rb=None, load=False, a_sel=A_STATE, b_sel=B_COEF, rb_idx=False, after=0):
        """acc (=|+=) A * B. A from state[ra] (a_sel STATE) or special, B from coef[rb] or special."""
        e = after
        if a_sel == A_STATE:
            e = max(e, self.rd_ok(ra))
        if a_sel in (A_ENV0, A_ENV1) or b_sel in (B_ENV0, B_ENV1):
            u = 0 if a_sel == A_ENV0 or b_sel == B_ENV0 else 1
            e = max(e, self.env_ready[u] - 1)           # read at n+1
        if rb_idx:
            e = max(e, self.tidx_ready)
        if load:
            # a new chain may only replace acc after the previous WB has read it
            e = max(e, self.wb_cycle - (self.MAC_LAT - 1))
        else:
            e = max(e, self.acc_last_mac + 0)
        c = self.place(e, enc(OP_MAC, a_sel, b_sel, int(load), int(rb_idx), 0, ra or 0, rb or 0),
                       f"mac{'=' if load else '+'}  A={'s[%02x]' % ra if a_sel == A_STATE else ['', 'one', 'env0', 'env1', 'diff0', 'diff1'][a_sel]}"
                       f" B={'c[%03x]%s' % (rb or 0, '|tidx' if rb_idx else '') if b_sel == B_COEF else ['', 'A', 'env0', 'env1'][b_sel]}")
        if a_sel == A_STATE:
            self.note_read(ra, c)
        if load:
            self.acc_first_load_after_wb = c
        self.acc_last_mac = c
        return c

    def wb(self, wa: int):
        """state[wa] = sat(acc >> 24); reads acc exactly when the chain's last MAC has landed."""
        e = max(self.acc_last_mac + self.MAC_LAT, self.wr_earliest(wa))
        c = self.place(e, enc(OP_WB, ra=wa), f"wb    s[{wa:02x}] <- acc")
        # a later load must not land before this read: load issue >= c - 3 (checked in mac())
        self.wb_cycle = c
        self.ready[wa] = c + self.WB_RD
        return c

    def mov(self, dst: int, src: int):
        self.mac(ra=src, rb=C_ONE, load=True)
        return self.wb(dst)

    def meter(self, idx: int, ra: int):
        c = self.place(self.rd_ok(ra), enc(OP_METER, ra=ra, rb=idx), f"meter m[{idx}] max|s[{ra:02x}]|")
        self.note_read(ra, c)
        return c

    def mstore(self, idx: int, a_sel: int, ra: int = 0):
        e = 0
        if a_sel == A_STATE:
            e = self.rd_ok(ra)
        elif a_sel in (A_ENV0, A_ENV1):
            e = self.env_ready[a_sel - A_ENV0] - 1
        c = self.place(e, enc(OP_MSTORE, a_sel, ra=ra, rb=idx), f"mstore m[{idx}] <- {['s[%02x]' % ra, 'one', 'env0', 'env1'][a_sel]}")
        if a_sel == A_STATE:
            self.note_read(ra, c)
        return c

    def out(self, ra_l: int, ra_r: int):
        c = self.place(self.rd_ok(ra_l), enc(OP_OUTL, ra=ra_l), f"outl  s[{ra_l:02x}]")
        self.note_read(ra_l, c)
        c2 = self.place(max(c + 1, self.rd_ok(ra_r)), enc(OP_OUTR, ra=ra_r), f"outr  s[{ra_r:02x}]")
        self.note_read(ra_r, c2)
        return c2

    def env1(self, u: int, ra: int):
        """diff[u] = state[ra] - env_hi[u]; csel[u] = sign."""
        e = max(self.rd_ok(ra), self.env_ready[u] - 1)
        c = self.place(e, enc(OP_ENV1, u=u, ra=ra), f"env1  u{u} diff = s[{ra:02x}] - env{u}")
        self.note_read(ra, c)
        self.csel_ready[u] = c + 2
        return c

    def env2(self, u: int, rb: int):
        """env[u] += diff[u] * coef[rb | csel[u]] (rb even: rising coefficient, rb+1 falling)."""
        assert rb % 2 == 0
        e = max(self.csel_ready[u], self.acc_last_mac + 0)
        c = self.place(e, enc(OP_ENV2, A_DIFF0 + u, B_COEF, 0, 0, u, 0, rb), f"env2  u{u} env += diff * c[{rb:03x}|csel]")
        self.env_ready[u] = c + self.MAC_LAT
        return c

    def cidx(self):
        c = self.place(self.env_ready[0], enc(OP_CIDX), "cidx  tidx <- bucket(env0)")
        self.tidx_ready = c + 1
        return c

    def end(self):
        c = self.place(max(self.slots) + 1 if self.slots else 0, enc(OP_END), "end")
        # the END must come after every pipeline effect has landed
        last = max(self.acc_last_mac + self.MAC_LAT, max(self.env_ready), self.wb_cycle + 1, c)
        if last > c:
            del self.slots[c], self.text[c]
            c = self.place(last, enc(OP_END), "end")
        return c

    def program(self) -> list[int]:
        n = max(self.slots) + 1
        return [self.slots.get(i, enc(OP_NOP)) for i in range(n)]


def eq_addr(c: int, b: int):
    base = S_EQ + 0x10 * c + 4 * b
    return base, base + 1, base + 2, base + 3      # X1, X2, Y1, Y2


def build() -> Sched:
    s = Sched()
    # 1. inputs
    for i in range(16):
        s.ldx(i, S_X + i)
    # 2. input gain + meters
    for i in range(16):
        s.mac(ra=S_X + i, rb=C_GIN + i, load=True)
        s.wb(S_T + i)
    for i in range(16):
        s.meter(i, S_T + i)
    # 3. mix
    for i in range(16):
        s.mac(ra=S_T + i, rb=C_GL + i, load=(i == 0))
    s.wb(S_L)
    for i in range(16):
        s.mac(ra=S_T + i, rb=C_GR + i, load=(i == 0))
    s.wb(S_R)
    # 4. master EQ, 4 biquads per channel, ADI convention (A1/A2 already negated)
    for b in range(N_BANDS):
        for c in range(2):
            src = (S_L, S_R)[c] if b == 0 else S_Y + 4 * c + (b - 1)
            x1, x2, y1, y2 = eq_addr(c, b)
            y = S_Y + 4 * c + b
            cb = C_EQ + 5 * b
            s.mac(ra=src, rb=cb + 0, load=True)
            s.mac(ra=x1, rb=cb + 1)
            s.mac(ra=x2, rb=cb + 2)
            s.mac(ra=y1, rb=cb + 3)
            s.mac(ra=y2, rb=cb + 4)
            s.wb(y)
            s.mov(x2, x1)
            s.mov(x1, src)
            s.mov(y2, y1)
            s.mov(y1, y)
    yl, yr = S_Y + (N_BANDS - 1), S_Y + 4 + (N_BANDS - 1)
    # 5. compressor: ms = L^2 + R^2 -> env0 -> table -> env1 (gain smoothing)
    s.mac(ra=yl, b_sel=B_SAME, load=True)
    s.mac(ra=yr, b_sel=B_SAME)
    s.wb(S_MS)
    s.env1(0, S_MS)
    s.env2(0, C_ATT)
    s.cidx()
    s.mac(a_sel=A_ONE, rb=C_TABLE, rb_idx=True, load=True)
    s.wb(S_G)
    s.env1(1, S_G)
    s.env2(1, C_GATT)
    # 6. output = eq out * smoothed gain
    s.mac(ra=yl, b_sel=B_ENV1, load=True)
    s.wb(S_OL)
    s.mac(ra=yr, b_sel=B_ENV1, load=True)
    s.wb(S_OR)
    s.meter(16, S_OL)
    s.meter(17, S_OR)
    s.out(S_OL, S_OR)
    s.mstore(18, A_ENV1)
    s.mstore(19, A_ENV0)
    s.end()
    return s


def coef_defaults() -> dict[int, int]:
    d = {}
    for i in range(16):
        d[C_GIN + i] = ONE
        d[C_GL + i] = ONE if i % 2 == 0 else 0
        d[C_GR + i] = ONE if i % 2 == 1 else 0
    for b in range(N_BANDS):
        d[C_EQ + 5 * b] = ONE
    d[C_ATT] = int(round(0.01 * ONE))
    d[C_REL] = int(round(0.0002 * ONE))
    d[C_GATT] = int(round(0.01 * ONE))
    d[C_GREL] = int(round(0.01 * ONE))
    for i in range(256):
        d[C_TABLE + i] = ONE
    d[C_MINUS_ONE] = (-ONE) & 0xFFFFFFFF
    d[C_ONE] = ONE
    return d


def write_files(out_dir: str, s: Sched):
    prog = s.program()
    with open(os.path.join(out_dir, "mixer_ucode.vh"), "w") as fh:
        fh.write("// Generated by tools/gen_ucode.py. Do not edit.\n")
        fh.write(f"// {len(prog)} instructions per frame.\n")
        fh.write("// Include inside an initial block: reg [31:0] rom [0:511].\n")
        for i, w in enumerate(prog):
            fh.write(f"rom[{i}] = 32'h{w:08x};  // {s.text.get(i, 'nop')}\n")
        for i in range(len(prog), 512):
            fh.write(f"rom[{i}] = 32'h{enc(OP_END):08x};\n")
    with open(os.path.join(out_dir, "coef_defaults.vh"), "w") as fh:
        fh.write("// Generated by tools/gen_ucode.py. Do not edit.\n")
        fh.write("// Include inside an initial block: reg [31:0] coef [0:511].\n")
        d = coef_defaults()
        for i in range(512):
            fh.write(f"coef[{i}] = 32'h{d.get(i, 0):08x};\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))
    ap.add_argument("--list", action="store_true")
    a = ap.parse_args()
    s = build()
    prog = s.program()
    if a.list:
        for i in range(len(prog)):
            print(f"{i:4d}  {prog[i]:08x}  {s.text.get(i, '')}")
    write_files(a.out, s)
    print(f"{len(prog)} cycles per frame ({len(prog) / 50:.1f} us at 50 MHz), "
          f"{sum(1 for i in range(len(prog)) if i not in s.slots)} nops")


if __name__ == "__main__":
    main()
