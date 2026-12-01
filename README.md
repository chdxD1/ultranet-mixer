<h1 align="center">Ultranet mixer</h1>

<p align="center">
  A 16-channel mixer for Behringer's Ultranet personal-monitoring bus.<br>
  Two Ultranet pairs in, a tiny FPGA decodes them, and either the FPGA or an ADAU1466 DSP does the mixing.
</p>

> **Status: works on the bench, one lane tested.** Lane 0 (pair 1-2) runs with zero decode errors,
> audio plays through both back ends, the web UI controls both. Lane 1 waits for the second receiver.
> Everything here is reverse engineered and hobby grade. No affiliation with Behringer or Music Tribe.

## What this is

Ultranet is the Cat5 link that carries 16 channels of 24-bit / 48 kHz audio from an X32 or a P16-I
to the P16-M personal mixers. Electrically it is two AES3-style pairs at 192 kHz, each carrying
eight channels (four 48 kHz periods per pair, the channel id in the LSBs of the audio word). Nothing
off the shelf decodes it, so this project does it on a Mojo V3 (Spartan-6 LX9) behind two MAX3280E
line receivers, and then offers two ways to mix the result:

| | `MODE=mixer` (default) | `MODE=tdm` (passthrough) |
|---|---|---|
| Mixing done by | the FPGA itself (`fpga/src/mixer_engine.v`) | an ADAU1466 SigmaDSP, SigmaStudio schematic |
| FPGA output | I2S, 48 kHz, straight into a PCM5102A DAC | two TDM8 lanes into the DSP's serial inputs |
| Features | 16 input gains, 16×2 mix with pan, 4-band master EQ, stereo RMS compressor, 20 meters | whatever the SigmaStudio schematic has (shipped: 16×2 mix, master compressor, 16+2 level meters) |
| Control path | USB serial to the Mojo, 8.24 coefficient words, status packets back | TCPi protocol to a Teensy 4 acting as the DSP's SPI programmer |
| Extra hardware | none | ADAU1466 board + Teensy 4 |
| Latency | a few samples (decode, mix, serialize), no ASRC; not measured | adds the DSP's ASRC and core delay |

Both are driven by the same browser UI (`web/`): channel strips with gain, fader, pan, mute, stereo
link, master volume, EQ, compressor and live meters.

<p align="center">
  <img src="docs/block-diagram.svg" width="900" alt="Signal flow: Ultranet pairs through MAX3280E receivers into the Mojo FPGA; mixer mode mixes on chip and drives the PCM5102A over I2S, passthrough mode sends two TDM8 lanes to an ADAU1466; the web server controls either">
</p>

## How it works

1. **Line receivers.** Each Ultranet pair goes through a MAX3280E (3.3 V, 52 Mbps RS-485/422 receiver)
   that turns the differential signal into a logic level for the FPGA.
2. **Decode on the FPGA** (`fpga/src/aes3_rx.v`, `ultranet_demux.v`). The 192 kHz AES3 stream is
   sampled at 150 MHz; pulses of 1, 2 and 3 unit intervals are classified with thresholds measured on a
   real link (they are not at the nominal midpoints), the preambles give subframe and block sync, and the
   channel id bits sort the samples into eight slots. A digital PLL locks a bit clock to the stream, so
   the whole output side runs on the X32's clock and needs no sample-rate converter as long as every
   source is the X32.
3. **Mix.** In mixer mode a microcoded engine with one 32×32 multiplier and a 72-bit accumulator runs
   a 243-cycle program per 48 kHz frame at 50 MHz: input gains and peak meters, the 16×2 mix, four
   biquads per side, an L²+R² detector with a 256-entry gain table, gain smoothing, output. Coefficients
   are 8.24 fixed point in a RAM that the host writes over the Mojo's USB serial port; a 32-word staging
   buffer plus commit word swaps a whole EQ section between two frames so there are no clicks. The
   program is generated and scheduled by `fpga/tools/gen_ucode.py`. In passthrough mode the FPGA just
   serializes the 16 channels as two TDM8 lanes and the ADAU1466 does the mixing.
4. **Control.** A standard-library Python server (`web/server.py`) serves the UI, computes gains from
   fader, pan and link state, generates EQ and compressor coefficients, and talks to whichever back end
   is selected (`--fpga /dev/ttyACM2` or the TCPi server of the DSP chain). The UI only knows parameter
   *names*; `mapping*.json` maps controls to names, and the name-to-address table comes from
   SigmaStudio's `ParamAddress.dat` or the hand-written `fpga_params.dat`.

## Repository layout

```
fpga/          Verilog for the Mojo V3, both builds, simulation, loader and status tools
  src/         decoder, demux, TDM/I2S transmitter with DPLL, mixer engine, UART protocol
  tools/       gen_ucode.py (engine program), mojo_load.py (replaces the Mojo Loader), mojo_status.py, mojo_diag.py
  sim/         Icarus Verilog testbenches (both builds, self-checking)
  ise/         Makefile for the ISE 14.7 command-line flow, one build directory per mode
  bitstreams/  prebuilt ultranet_mixer.bin and ultranet_tdm.bin
  PROTOCOL.md  serial protocol, coefficient map, engine details for the mixer build
web/           the mixer UI and server, FPGA client, mappings, tests
dsp/           the ADAU1466 path: SigmaStudio project, TCPi server, Teensy SPI/I2C bridge, DSP tools
docs/          block diagram
```

## Quick start, mixer mode

Hardware: Mojo V3, two MAX3280E on the Ultranet pairs (RJ45 pins 1/2 and 3/6), a PCM5102A board.

| PCM5102A | Mojo |
|---|---|
| BCK / LCK / DIN | P30 / P29 / P27 |
| SCL, FMT, FLT, DMP | GND (FMT **must** be grounded, floating selects left-justified and is very loud) |
| XMT | 3.3 V |
| VCC / GND | 5 V / GND |

```
pip install pyserial
python3 fpga/tools/mojo_load.py --port /dev/ttyACM2 --flash --verify fpga/bitstreams/ultranet_mixer.bin
python3 fpga/tools/mojo_status.py                       # lock flags, counters, meters
python3 web/server.py --fpga /dev/ttyACM2 --bind 0.0.0.0 --port 8080
```

Open `http://<host>:8080/`. Settings persist in `web/state_fpga.json`.

## Quick start, passthrough mode

Flash `fpga/bitstreams/ultranet_tdm.bin`, wire Mojo P40/P41/P34 to the DSP's BCK_I0/LRCK_I0/SDAT_I0
(and P35/P32/P33 to port 1), program the DSP with `dsp/sigmastudio/ultranet_mixer.dspproj`, then:

```
dsp/tools/tcpi_server.py --serial /dev/ttyACM3 --spi      # Teensy bridge, serves SigmaStudio's TCPIP protocol on 8086
python3 web/server.py                                     # http://127.0.0.1:8080/
```

`dsp/README.md` covers the board, the USBi header, the Teensy bridge, running SigmaStudio under Wine
and the DSP-side details.

## Building the FPGA

Xilinx ISE 14.7 is the only toolchain for the Spartan-6. The flow is command line only
(`fpga/ise/Makefile`: xst, ngdbuild, map, par, trce, bitgen), under **bash**:

```
source /opt/Xilinx/14.7/ISE_DS/settings64.sh
make -C fpga/ise MODE=mixer          # -> fpga/bitstreams/ultranet_mixer.bin
make -C fpga/ise MODE=tdm            # -> fpga/bitstreams/ultranet_tdm.bin
make -C fpga/ise MODE=mixer flash    # write to the Mojo's flash
cd fpga/sim && ./run.sh              # Icarus Verilog, both testbenches, prints PASS
```

The mixer build uses about 63 % of the LX9's slices, 3 block RAMs and 4 DSP48A1s; the passthrough build
with its diagnostic UART about 91 %. Both meet timing.

## Tests

```
python3 web/test_fpga.py      # FPGA back end over a fake serial port
python3 web/test_server.py    # DSP back end against tcpi_server.py --mock
```

## History and related work

- The author's first Ultranet receiver was a Teensy 4 sketch written in 2020 and 2021 that decoded one
  pair in software and output its eight channels over I2S. This repository is the follow-up: both
  pairs, a proper mixer, and a control surface in the browser. The Teensy code is not included here.
- [xn--nding-jua/UltranetReceiver](https://github.com/xn--nding-jua/UltranetReceiver) by Christian Nöding
  decodes Ultranet on a MAX10 FPGA and documents the stream format; it confirmed the channel-id scheme
  used here.
- [Hackaday: Reverse engineering the Behringer Ultranet protocol](https://hackaday.com/2024/03/05/reverse-engineering-the-behringer-ultranet-protocol)
  and the [groupdiy thread](https://groupdiy.com/threads/behringers-ultranet-reversed.86820) for the
  electrical side.
- [wwolandaz/m1-drv-public](https://github.com/wwolandaz/m1-drv-public) (USBi driver, TCPi protocol
  notes) and [Wei1234c/TCPi](https://github.com/Wei1234c/TCPi) for talking to SigmaStudio without its
  dongle.
- [embmicro/mojo-base-project](https://github.com/embmicro/mojo-base-project) for the Mojo's AVR
  interface modules (`fpga/src/mojo_*.v`).

## Trademarks

ULTRANET and BEHRINGER are trademarks of Music Tribe Global Brands Ltd., Behringer's parent company
(ULTRANET: US trademark application serial 90124374, filed 2020). X32 and P16 are their product names.
SigmaStudio and SigmaDSP are trademarks of Analog Devices. This project is an independent hobby
reverse-engineering effort and is not endorsed by or affiliated with any of them.
