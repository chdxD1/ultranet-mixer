# ADAU1466 side

Board: MediaWorks "ADAU1466 DSP Core Board" v2.5 (Taobao), 12.288 MHz
crystal on board, all four serial in/out ports, S/PDIF in/out, MCLK out,
MP6/MP7, AuxADC0..5 and a 10-pin USBi header (both I2C and SPI lines) on
0.1" headers. Not the ADI eval board, so no onboard codec and no EEPROM
jumpering to worry about.

## Project state (sigmastudio/ultranet_mixer.dspproj)

Built on 2026-12-01 through the Wine/Teensy chain below. Contains:
TCPIPADAU146x (127.0.0.1:8086) -> ADAU1466; serial inputs 0 and 1 as slave
TDM8 (24 bit, delay 1, pulse LRCLK, positive polarity, clock domains 0/1);
ASRC0..3 <- serial input 0 pairs 0/1..6/7, ASRC4..7 <- serial input 1 pairs
16/17..22/23, all at clock generator 1 (48 kHz); schematic: AsrcIn1 (ch 0)
-> Output1 (serial out 0 ch 0), AsrcIn2 (ch 0) -> SpdifOut1 (S/PDIF TX L).
Compiles and downloads; PLL locked, core running. Still to do: enable the
S/PDIF transmitter on the SPDIF_TX register page (done live via register
0xF690 for now), stereo/16-channel mixer schematic, audio check.

Verified 2026-12-01: audio from the Ultranet reaches the DSP core through
serial input 0 and the ASRCs (both paths read the same level). The level
detector's `*.rms` parameter in ParamAddress.dat is a mean square (8.24), so
dB = 10*log10(value). `tools/level_watch.py` reads it live.

`tools/asrc_watch.py` prints the ASRC lock bits live (ASRC0-3 = lane 0,
ASRC4-7 = lane 1); it is the quickest check that the Mojo's TDM clocks reach
the serial input pins.

## Listening: PCM5102A on serial output 0 (verified 2026-12-01)

Serial output 0 is left at its default: I2S master, 48 kHz, 64 BCLK per
frame, 24-bit. A PCM5102A breakout plays it directly:

| PCM5102A board | DSP board |
|---|---|
| BCK / DIN / LCK | BCK_O0 / SDAT_O0 / LRCK_O0 (top edge row, next to the USBi_* pins) |
| SCL (SCK master clock in) | GND, so the DAC runs from its PLL |
| FMT, FLT, DMP | GND (I2S, normal filter, no de-emphasis) |
| XMT | 3.3 V (unmute) |
| VCC / GND | 5V0 / GND |

Ultranet -> MAX3280E -> Mojo -> TDM8 -> ADAU1466 ASRC -> core -> I2S -> DAC
plays the music from the Ultranet source.

## SigmaStudio project settings for the Mojo TDM feed

* Hardware configuration: ADAU1466, PLL from the 12.288 MHz crystal, core
  at 48 kHz.
* Serial input 0 and 1: slave, TDM8, 32 bits/channel, LRCLK pulse mode,
  1 BCLK data delay, BCLK falling edge drives data. See `../fpga/README.md`.
* Route SDATA_IN0 ch0..7 and SDATA_IN1 ch0..7 into ASRC0..7 and take the
  ASRC outputs into the schematic. Do not use the serial inputs directly,
  they are not synchronous to the crystal.
* Output on serial output 0 (or S/PDIF out for a quick check).

## USBi header on the board (2x5, pin 1 marked on the back)

The board's USBi header carries the standard ADI USBi ribbon pinout (AN-1006,
J1 pins 3..12 go to the 10-way ribbon), so a straight ribbon, pin 1 to pin 1,
is correct. Silkscreen on the back: SCLs/NC, SDAs/5V0, MISOs/NC, SCKs/MOSIs,
SSs/GND.

| ribbon pin | USBi signal | board | needed for I2C | needed for SPI |
|---|---|---|---|---|
| 1 | SCL | SCLs | yes | no |
| 2 | MCLK out | NC | | |
| 3 | SDA | SDAs | yes | no |
| 4 | +5 V from the USBi (switched) | 5V0 | no, board has its own supply | no |
| 5 | MISO (COUT) | MISOs | no | yes |
| 6 | RESET (active low) | NC | | |
| 7 | SCK (CCLK) | SCKs | no | yes |
| 8 | MOSI (CDATA) | MOSIs | no | yes |
| 9 | SS (CLATCH1) | SSs | no | yes |
| 10 | GND | GND | yes, always | yes, always |

With jumper wires instead of the ribbon: for I2C connect 1, 3 and 10; for
SPI connect 5, 7, 8, 9 and 10. Never both groups at once (toggling SS puts
the ADAU1466 into SPI mode). A missing ground is the classic cause of a
bus with no acknowledgement.

## Teensy 4 as the programmer (instead of the USBi)

`teensy_bridge/` is a small PlatformIO sketch that makes a Teensy 4.0/4.1 an
I2C master driven over USB serial. The TCPi server talks to it with
`--serial`, so SigmaStudio needs nothing different:

| Teensy | board USBi header | label |
|---|---|---|
| 19 (SCL) | pin 1 (square pad) | SCLs |
| 18 (SDA) | pin 3 | SDAs |
| GND | pin 10 | GND |
| VIN (optional, 5 V from USB) | pin 4 | 5V0 |

```
cd dsp/teensy_bridge && pio run -e teensy40 -t upload     # or -e teensy41
dsp/tools/tcpi_server.py --serial /dev/ttyACM0             # scans the bus, then serves port 8086
```

SPI (what actually worked on this board; I2C never got an acknowledge even
with healthy 3.3 V pull-ups on the header):

| Teensy | board USBi header | label |
|---|---|---|
| 10 (CS) | pin 9 | SSs |
| 11 (MOSI) | pin 8 | MOSIs |
| 12 (MISO) | pin 5 | MISOs |
| 13 (SCK) | pin 7 | SCKs |

```
dsp/tools/tcpi_server.py --serial /dev/ttyACM3 --spi
dsp/tools/teensy_i2c.py -p /dev/ttyACM3 mode spi; dsp/tools/teensy_i2c.py read 0 0xF000 2   # 0060
```

The SPI side is bit-banged (mode 3, about 1 MHz) so the pins are a free
choice; the bridge sends the three SS pulses that switch the ADAU146x slave
port to SPI. Once in SPI mode the chip ignores I2C until a hardware reset.

The bridge splits long blocks into word-aligned I2C transactions itself
(the ADAU146x auto-increments per 32-bit word in memory and per 16-bit
word in the register space). 400 kHz, internal pull-ups; add 4.7 k to
3.3 V if the wires are long.

## SigmaStudio on Linux (Wine) and control from Linux

SigmaStudio is Windows only, but it runs under Wine once the real .NET
Framework replaces Wine Mono (SigmaStudio's obfuscated IL makes Mono throw
`InvalidProgramException`). The prefix lives in `~/.wine-sigma`:

```
sudo pacman -S wine winetricks
WINEPREFIX=~/.wine-sigma WINEARCH=win64 wineboot -u
WINEPREFIX=~/.wine-sigma W_OPT_UNATTENDED=1 winetricks -q -f dotnet48
WINEPREFIX=~/.wine-sigma wine winecfg -v win7      # winetricks leaves XP, .NET 4.8 refuses XP
tools/sigmastudio.sh install ~/Downloads/adi_sigmastudio-rel4.7-x64.exe
tools/sigmastudio.sh                                # launch
```

The USBi cannot be used from inside Wine (it needs Cypress's kernel driver),
so SigmaStudio talks to the DSP through its TCPIP channel instead:

```
tools/sigmastudio.sh server          # = tcpi_server.py --driver ~/src/m1-drv-public/tools
```

In the Hardware Configuration tab use a **TCPIPADAU146x** block (right
click, Show TCPIP Settings: 127.0.0.1, port 8086, Open Connection) instead
of USBi, wire it to the ADAU1466 block, and Link/Compile/
Download works as on Windows. The ADAU145x/146x TCPIP blocks speak a
widened variant of the TCPi frames (32-bit length fields, 14-byte headers);
the server detects it from the first frame. It forwards each register read
and write to the USBi over libusb (driver: https://github.com/wwolandaz/m1-drv-public,
`git clone` it to `~/src`). It defaults to I2C address 0x38 (ADDR1/ADDR0
jumpers low); `--spi` switches the DSP to SPI, `--mock` logs without hardware,
`-v` prints every transfer. The USBi needs a udev rule, installed as
`/etc/udev/rules.d/70-adi-usbi.rules` (0456:7031, TAG+="uaccess").
`tools/adau_probe.py` reads a few registers through the same driver to
prove the chain works.

Only one process may own the dongle at a time (its read sequence is
stateful; a second talker hangs its 8051 until it is replugged). Stop the
server before running the probe and vice versa.

For the ESP32 later: the TCPIP channel is the same framed protocol
(documented in the m1-drv repo's PROTOCOL.md and in Wei1234c/TCPi), so an
ESP32 listening on port 8086 replaces the server and the USBi: SigmaStudio
programs the DSP over WiFi, and the same firmware does the runtime
parameter writes for the mixer UI.

## Register notes (ADAU145x/146x)

* I2C 7-bit address 0b01110 ADDR1 ADDR0 = 0x38..0x3B, data big endian,
  16-bit register address.
* SPI: chip byte 0x00 write / 0x01 read, then 16-bit address, then data.
  Control port starts in I2C after reset; three SS pulses switch to SPI.
* Parameter format 8.24 fixed point, 32-bit. Safeload: data in
  0xF5A0..0xF5A4, address 0xF5A5, count 0xF5A6 (triggers the load).

## Mixer on the FPGA instead of the DSP (fpga/, MIXER build)

The Mojo can do the whole mixer itself: `make -C fpga/ise MODE=mixer flash`
builds and flashes a bitstream in which a microcoded 8.24 engine (one
multiplier, 243 cycles per 48 kHz frame at 50 MHz) applies input gain, the
16x2 mix, a 4-band master EQ and a stereo RMS compressor, and drives the
PCM5102A directly over I2S. The ADAU1466 is then out of the chain. The
coefficient map, the serial protocol and the signal flow are in
`fpga/PROTOCOL.md`; `fpga/tools/mojo_status.py` prints the status packets
(lock flags, counters, 16+2 peak meters, compressor gain) and can write
single coefficients.

| PCM5102A board | Mojo |
|---|---|
| BCK | P30 (or P40, the lane-0 TDM pin, carries the same signal) |
| LCK | P29 (or P41) |
| DIN | P27 (or P34) |
| SCL, FMT, FLT, DMP | GND |
| XMT | 3.3 V |
| VCC / GND | 5 V / GND on the Mojo header |

The web UI is unchanged, only the back end differs:
`python3 web/server.py --fpga /dev/ttyACM2 --bind 0.0.0.0 --port 8080`
(see "FPGA back end" below). The I2S clock is the Ultranet clock recovered
by the FPGA's DPLL (the DAC's own PLL cleans it up), so nothing needs an
ASRC as long as all audio comes from the X32. Lane 0 is the clock reference,
lane 1 is latched against it (both come from the same X32 clock).
`make MODE=tdm` restores the two-TDM8-lanes build for the DSP chain.

## Web control (web)

A small local mixer UI: 16 channel strips (input gain, level fader with a
level meter beside it, pan, mute, a LINK button per pair), master volume, master 3-band EQ, master
compressor, master meters with a gain-reduction readout and the ASRC/PLL
lock state, served by a standard-library Python server. It talks to the DSP through the running
TCPi server, so start that first:

```
dsp/tools/tcpi_server.py --serial /dev/ttyACM3 --spi      # or sigmastudio.sh server; port 8086
python3 web/server.py                                 # then open http://127.0.0.1:8080/
```

Options: `--dsp host:port` (default 127.0.0.1:8086), `--params path`
(default `dsp/sigmastudio/ultranet_mixer_IC 1/ParamAddress.dat`), `--port 8080`,
`--bind 127.0.0.1`, `--mapping web/mapping.json`, `--state web/state.json`
(fader positions and channel names are persisted there; `--state ''` disables
it). SigmaStudio may stay connected to the TCPi server at the same time.

Workflow: after a SigmaStudio compile press **Reload map** (re-reads
ParamAddress.dat, the addresses move), after a download press **Apply all**
(the download resets every parameter, this re-sends the cached UI state).
LINK (between strips 1+2, 3+4, ... 15+16) makes a pair stereo: both
faders follow either one, mute acts on both, the odd channel is fixed hard
left and the even one hard right (pans disabled), input gain stays per
channel; unlinking keeps the values. Mixer gains are computed from level,
pan and master volume with a constant-power pan law (centre = -3 dB per
side); the master volume
(-inf..+6 dB) has no DSP block, it scales all 32 `vol_OO_II` gains. The EQ
sections are written as five-word safeloads through `__SafeLoad_Module__`
so a filter never runs on a half-updated coefficient set.

The master compressor is SigmaStudio's RMS compressor
(`TwoChanRMS*_FullRange1.points`): a 54-entry gain table, entry k = linear
gain at detector level -133 + 3k dB, interpolated by the DSP. The server
generates it from threshold, ratio (1..20 or `inf`), knee width and make-up
gain (soft knee: g = -(1-1/R)(L-T+W/2)^2/(2W) inside T +- W/2), clamps the
pre-make-up curve to [0, 1] and to SigmaStudio's default table (1.0, last
entry 0.7071), applies the make-up after that, and writes the 54 words as
eleven consecutive 5-word safeloads (the last one 4 words) 1.5 ms apart,
as SigmaStudio does. `.tc`, `.hold` and `.decay` are left alone.

Development without hardware:

```
python3 dsp/tools/tcpi_server.py --mock --port 18086
python3 web/server.py --dsp 127.0.0.1:18086 --port 8081
python3 web/test_server.py          # starts its own mock on 18086 if none is running
python3 web/test_fpga.py            # FPGA back end over an in-memory fake serial port
```

### FPGA back end (`--fpga`)

The same UI drives the Mojo FPGA mixer (`fpga/`, protocol and coefficient
map in `fpga/PROTOCOL.md`) instead of the ADAU1466:

```
python3 web/server.py --fpga /dev/ttyACM2 --bind 0.0.0.0 --port 8080
```

`--fpga PORT` swaps the TCPi client for `web/fpga_client.py`
(`FpgaClient`, pyserial, 500000 baud, DTR held low so the Mojo's AVR does
not drop into its bootloader; `--baud` overrides the rate) and changes the
defaults of `--params` to `web/fpga_params.dat`, `--mapping` to
`web/mapping_fpga.json` and `--state` to `web/state_fpga.json`; an
explicit option still wins. Nothing else changes: faders, pan law, links,
master volume, EQ and compressor settings are computed as before and end
up as 8.24 words in the FPGA's coefficient RAM, one `C3 AH AL D3 D2 D1 D0 CK`
frame per word, all words of one update in a single `write()`. The server
starts even when the port is missing and retries opening it every second;
the UI shows "DSP unreachable" until status packets arrive.

What differs from the DSP, all of it in `mapping_fpga.json` / `fpga_params.dat`:

* `fpga_params.dat` is a hand-written ParamAddress.dat (`name<TAB>address`):
  `Fpga.gin0..15` (0x000), `Fpga.gl00..15` / `Fpga.gr00..15` (0x010 / 0x020),
  `Fpga.eq.{B0,B1,B2,A1,A2}_1..4` (0x040, FPGA band b = UI band b+1),
  `Fpga.comp.att/rel/gatt/grel` (0x060), `Fpga.comp.table` (0x100, 256 words),
  `Fpga.meter.ch0..15` (0x200), `Fpga.meter.outL/outR/gain/env` (0x210..0x213).
* There is no readback. Atomic updates use the FPGA's 32-word staging buffer
  (0x080) and commit word (0x0A0): `FpgaClient.safeload()` stages the words
  and commits, the engine copies them between two frames, so EQ bands switch
  without a click (`method: safeload`). `FpgaClient` answers coefficient
  reads from its own copy of what it wrote (or the power-up default from
  PROTOCOL.md), meter reads (0x200..0x213) from the newest 100-byte status
  packet (a daemon thread hunts for the `A5 5A` sync and keeps the latest
  one), and the UI's lock LEDs from pseudo registers: `0xF000` lock word
  (lane 0 locked fills bits 0..3, lane 1 bits 4..7, so the eight "ASRC" LEDs
  show the two Ultranet lanes), `0xF001` I2S DPLL lock, `0xF002` 1 while
  status packets keep arriving, `0xF003` `wr_count`, `0xF004`
  `flags0 | flags1 << 8`, `0xF010..0xF015` the six lane counters. When no
  packet arrived for a second, meter and register reads fail and the UI
  shows the link as down (writes still go out).
* Meters are peaks, `"format": "peak"` (dB = 20 log10(v), v = raw / 2^24),
  the master meters are `Out L` / `Out R`; the gain reduction readout uses
  the `"gain_reduction": {"gain": "Fpga.meter.gain"}` form,
  gr = 20 log10(gain) - make-up.
* The compressor table has 256 entries on the FPGA's bucket grid
  (`"levels": "fpga_buckets"`: idx = 8 p + m, level = 10 log10(2^(p-24)
  (1 + (m + 0.5)/8)), about -72 .. +24 dB, `fpga_client.comp_levels()`),
  written as one 2048-byte block (`"write": "direct"`), default table 1.0
  throughout. The `detector` section holds the time constants (attack 5 ms,
  release 150 ms, gain smoothing 2 ms); their one-pole coefficients
  `1 - exp(-1 / (tau fs))` go to `comp.att/rel/gatt/grel` with every
  compressor change and on **Apply all**.
* Four EQ bands (100 Hz peaking/low shelf, 1 kHz, 4 kHz, 8 kHz
  peaking/high shelf) instead of three.

HTTP API: `GET /api/params` (parsed map plus which names each control
resolved to, incl. `channel_meters`), `GET /api/state` (cached UI values),
`GET /api/meters` (one request per 200 ms poll: `channels` = 16 dB values in
channel order, `null` where the channel has no detector; `meters` = the
remaining `*.rms` as labelled master meters; `gain_reduction_db`; ASRC_LOCK
bits, PLL_LOCK, CORE_STATUS), `POST /api/set` with
`{"name": ..., "value": linear}` or `{"control": "level|pan|mute|input_gain|name|link|master_volume",
"channel": n, "value": ...}` (`link` takes either channel of the pair and
true/false; `pan` is refused with 400 while linked), `POST /api/eq` with `{"band": 1..3, "type":
"peaking|lowshelf|highshelf", "freq": Hz, "gain_db": dB, "q": Q}`,
`GET/POST /api/comp` (`{"threshold": dB, "ratio": 1..20 or "inf", "knee": dB,
"makeup": dB}`, the GET returns the settings plus the generated curve),
`POST /api/reload`, `POST /api/apply`.

### mapping.json

Nothing in the server knows a parameter address; `mapping.json` maps UI
controls to *name patterns* that are looked up in ParamAddress.dat. A
pattern is a Python `str.format` template with `{ch}` (channel 0..15, also
`{ch:02d}`), `{coef}` and `{band}`, followed by an `fnmatch` match (`*`,
`?`). When several names match, the lowest address wins. A control whose
pattern matches nothing is reported as unresolved and the UI hides it, so
the master volume and compressor sections appear as soon as the schematic
has blocks whose names match.

```
"controls": {
  "input_gain":    {"section": "channel", "pattern": "ASRCInwithGainAlg2.gain{ch}", "kind": "db", "min": -60, "max": 20, "default": 0},
  "master_volume": {"section": "master",  "virtual": "mixer_scale", "kind": "db", "min": -90, "max": 6, "default": 0}
},
"mixer":    {"left": "NxNMixS3004p6Alg1.vol_00_{ch:02d}", "right": "NxNMixS3004p6Alg1.vol_01_{ch:02d}"},
"eq":       {"pattern": "EQFilterSPS300Alg1.{coef}_{band}", "coefs": ["B2","B1","B0","A2","A1"], "bands": {"1": {"types": [...], "default": {...}}, ...}},
"meters":   {"pattern": "*.rms", "floor_db": -100,
             "channels": ["SingleBandLevelDetS3003.rms", "SingleBandLevelDetS3005.rms", "SingleBandLevelDetS3006.rms", ... 16 names],
             "labels": {"SingleBandLevelDetS3001.rms": "Master L", "*_FullRange1.rms": "Comp detector", ...},
             "gain_reduction": {"pre": "SingleBandLevelDetS3002.rms", "post": "SingleBandLevelDetS3004.rms"}},
"compressor": {"points": "TwoChanRMS*_FullRange*.points", "count": 54, "level_start_db": -133, "level_step_db": 3,
               "default_table": {"gain": 1.0, "last": 0.70710678}, "write": "safeload",
               "threshold": {"min": -60, "max": 0, "default": 0}, "ratio": {...}, "knee": {...}, "makeup": {...}},
"safeload": {"data": "__SafeLoad_Module__.data_SafeLoad", "address": "...", "num_lower": "...", "settle_ms": 1.5},
"registers": {"asrc_lock": "0xF580", "pll_lock": "0xF004", "core_status": "0xF405"}
```

`kind` is `db` (UI value in dB, written as 10^(dB/20)), `linear` (written as
is) or `bool`; `section` is `channel` (one per strip, pattern gets `{ch}`)
or `master` (one per schematic); `virtual: "mixer_scale"` marks a control
the server computes into the mixer gains instead of writing a block of its
own. `meters.channels` is an explicit list, index = channel (SigmaStudio
numbers the detectors in creation order, S3003, S3005, S3006..S3009,
S30010..S30019, so a pattern cannot express it); a name that is not in the
file leaves that strip's meter empty. Every other `*.rms` is a master
meter: `labels` are tried in order, first fnmatch wins, otherwise the label
is the name before the dot; `gain_reduction` names the two meters whose dB
difference (post - pre) is shown as gain reduction. The compressor
`write` can be `safeload` (default) or `direct` (one 216-byte block write).
To hook up a block that the schematic gains later, rename the block in
SigmaStudio so its parameter names match, or change the pattern here and
press Reload map.
