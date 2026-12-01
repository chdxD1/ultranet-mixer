# Mojo mixer: serial protocol and coefficient map

The `MIXER` build of `ultranet_top` mixes the 16 Ultranet channels on the
FPGA (input gain, L/R mix with pan, master EQ, stereo RMS compressor) and
drives a PCM5102A over I2S directly. No ADAU1466 in the chain.

Everything goes over the Mojo's USB serial port (AVR bridge, `/dev/ttyACM2`
here), 500000 baud 8N1. Keep DTR low when opening the port (a DTR toggle
puts the AVR into bootloader mode), see `tools/mojo_diag.py`.

## Build, flash, check

```
source /opt/Xilinx/14.7/ISE_DS/settings64.sh      # bash
make -C fpga/ise MODE=mixer flash                   # MODE=tdm: the ADAU1466 build; bash only
python3 fpga/tools/mojo_status.py                   # status packets
fpga/sim/run.sh                                     # Icarus: TDM and MIXER testbenches
```

The engine's program comes from `tools/gen_ucode.py` (scheduler + encoder;
`--list` prints the per-cycle schedule), which the Makefile runs when it
changes. Simulation checks the mix, EQ and compressor paths bit-exactly
against hand-computed values and parses the status packets.

## Host -> FPGA: coefficient write (8 bytes)

```
C3  AH AL  D3 D2 D1 D0  CK
```

* `AH AL`: 16-bit big-endian word address (0x000..0x1FF used)
* `D3..D0`: 32-bit big-endian two's complement, 8.24 fixed point (1.0 = 0x01000000)
* `CK` = AH ^ AL ^ D3 ^ D2 ^ D1 ^ D0

The parser waits for `C3`, takes the next 7 bytes, checks `CK`. A bad
checksum drops the frame. A gap of more than ~10 ms between bytes resets
the parser to "waiting for C3". Each accepted write increments `wr_count`
in the status packet, so the host can verify delivery.

No readback: the host keeps its own copy of what it wrote.

## FPGA -> host: status packet, every 2^20 cycles of 50 MHz (20.97 ms), 100 bytes, big-endian

```
off  size  field
  0   2    A5 5A           sync
  2   1    version = 2
  3   1    seq             packet counter
  4   1    wr_count        accepted coefficient writes (mod 256)
  5   1    flags0          bit0 rx0 locked, bit1 rx1 locked, bit2 dpll (I2S clock) locked,
                           bit3 lane0 signal, bit4 lane1 signal,
                           bit5 lane0 id-sequence error, bit6 lane1 id-sequence error,
                           bit7 reference lane (0 = lane 0, 1 = lane 1)
  6   1    flags1          bit0 lane0 parity error, bit1 lane1 parity error,
                           bit2 engine overrun (new frame before the previous mix finished)
  7   1    reserved (0)
  8   12   6 x u16         lane0: decode errors, subframes, 48 kHz groups; lane1: same.
                           Free-running counters sampled per packet, host takes deltas.
 20   80   20 x u32        meters, see below
100        end
```

Meters (each a 32-bit word, unsigned 8.24 unless noted, reset every packet window):

| index | meaning |
|---|---|
| 0..15 | channel 0..15 peak abs sample after input gain (0x01000000 = 0 dBFS) |
| 16 | output L peak abs (after compressor) |
| 17 | output R peak abs |
| 18 | compressor gain actually applied (smoothed), 8.24 (1.0 = no reduction) |
| 19 | compressor detector: mean-square envelope of L^2 + R^2, 8.24 |

Peak -> dBFS: `20 * log10(v / 2^24)`. Gain reduction in dB: `20 * log10(meter18 / 2^24) - makeup_db`.

## Coefficient map (word addresses, all 8.24 signed)

| address | name | default | meaning |
|---|---|---|---|
| 0x000 + i | `gin[i]` i = 0..15 | 1.0 | input gain of channel i (meters are after it) |
| 0x010 + i | `gl[i]` | 1.0 for even i, else 0 | gain of channel i into L |
| 0x020 + i | `gr[i]` | 1.0 for odd i, else 0 | gain of channel i into R |
| 0x040 + 5b + k | `eq[b].{B0,B1,B2,A1,A2}` b = 0..3, k = 0..4 | B0 = 1, rest 0 | master EQ band b, same coefficients for L and R. ADI convention: `y = B0 x + B1 x1 + B2 x2 + A1 y1 + A2 y2` |
| 0x060 | `comp.att` | 0.01 | detector one-pole coefficient while the level rises: `env += (ms - env) * coef` per sample |
| 0x061 | `comp.rel` | 0.0002 | same while the level falls |
| 0x062 | `comp.gatt` | 0.01 | gain smoothing coefficient (gain rising) |
| 0x063 | `comp.grel` | 0.01 | gain smoothing coefficient (gain falling) |
| 0x0FE | constant -1.0 | -1.0 | used by the engine, do not write |
| 0x0FF | constant 1.0 | 1.0 | used by the engine, do not write |
| 0x100 + idx | `comp.table[idx]` idx = 0..255 | 1.0 | gain for detector bucket idx, see below |

Time constant tau (s) -> coefficient: `1 - exp(-1 / (tau * 48000))`.

### Compressor detector bucket

`env` is the unsigned 8.24 mean-square envelope of `L^2 + R^2` (a 0 dBFS sine
on both channels gives 1.0, on one channel 0.5). With `e` the 32-bit integer
value of `env`:

```
p   = index of the highest set bit of e (0..31), idx = 0 if e == 0
m   = the three bits below that bit
idx = p * 8 + m
```

so bucket idx covers `e in [2^p * (1 + m/8), 2^p * (1 + (m+1)/8))`. The host
computes the table from its threshold / ratio / knee / make-up with the bucket
centre as level:

```
ms       = 2^(p - 24) * (1 + (m + 0.5) / 8)
level_dB = 10 * log10(ms)              (-72 dB at idx 0 ... +23.9 dB at idx 255;
                                        for p < 3 the missing low bits read as 0)
```

The engine applies the table gain through the smoothing one-pole
(`comp.gatt` / `comp.grel`), then multiplies L and R by it.

## Signal flow in the engine (per 48 kHz frame)

```
x[i] = lane sample (24 bit -> 8.24), zero if the lane is not locked
t[i] = x[i] * gin[i]                    meter[i] = max |t[i]|
L = sum t[i] * gl[i],  R = sum t[i] * gr[i]
L, R -> EQ band 0..3 (cascaded biquads, shared coefficients)
ms = L^2 + R^2 -> env one-pole (att/rel) -> table[idx] -> gain one-pole -> g
out = sat24(L * g), sat24(R * g)        meter[16], meter[17] = max |out|
meter[18] = g, meter[19] = env
```

Internal word format is 8.24 with saturation on every write-back, like the
ADAU1466. The engine runs at 50 MHz, about 350 cycles per frame.

## I2S output (PCM5102A, FMT pin low)

| Mojo pin | signal |
|---|---|
| P30 | BCK, 3.072 MHz (64 fs) |
| P29 | LRCK, 48 kHz, low = left |
| P27 | DIN, 24-bit MSB first, one BCK after the LRCK edge |

The same three signals also appear on the lane-0 TDM pins P40 / P41 / P34,
so the DAC can be wired to either set. SCK of the PCM5102A stays at GND.
