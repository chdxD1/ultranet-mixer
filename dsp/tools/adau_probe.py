#!/usr/bin/env python3
"""Talk to the ADAU1466 through the Analog Devices USBi from Linux.

Uses the libusb-based USBi driver from https://github.com/wwolandaz/m1-drv-public
(tools/usbi.py + tools/spt.py). Clone it and point --driver at its tools dir:

    git clone https://github.com/wwolandaz/m1-drv-public ~/src/m1-drv-public
    python3 adau_probe.py --driver ~/src/m1-drv-public/tools

Default is a read-only I2C probe of the four possible ADAU146x addresses.
--spi switches the DSP to SPI mode (three dummy transfers, as SigmaStudio
does) and reads via SPI, chip address 0.

Needs python-pyusb and permission on the USB device (udev rule or sudo).
"""
import argparse
import sys

REGS = {
    0xF000: "PLL_CTRL0 (reset 0x0060)",
    0xF001: "PLL_CTRL1 (reset 0x0000)",
    0xF003: "PLL_ENABLE",
    0xF004: "PLL_LOCK (1 = locked)",
    0xF400: "START_PULSE",
    0xF402: "HIBERNATE",
    0xF403: "START_CORE",
    0xF890: "PANIC_FLAG",
}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--driver", required=True, help="directory containing usbi.py and spt.py")
    ap.add_argument("--spi", action="store_true", help="use SPI instead of I2C")
    ap.add_argument("--addr", type=lambda x: int(x, 0), default=None,
                    help="7-bit I2C address (default: try 0x38..0x3B)")
    args = ap.parse_args()

    sys.path.insert(0, args.driver)
    import usbi  # noqa: E402

    dev = usbi.find_device(lock=True)
    print(f"USBi {dev.idVendor:04x}:{dev.idProduct:04x}, firmware running: {usbi.is_running(dev)}")
    print("ping:", usbi.ping(dev))

    def dump(chip, fmt):
        for reg, name in REGS.items():
            d = usbi.read_bytes(dev, chip, reg, 2, fmt=fmt, tries=20, timeout=300)
            print(f"  0x{reg:04X} = 0x{d.hex()}  {name}")

    try:
        if args.spi:
            # three SS pulses put the ADAU146x control port into SPI mode
            for _ in range(3):
                usbi.write_bytes(dev, 0, 0xF890, b"\x00\x00", fmt=usbi.FORMAT_SPI, wait=False)
            print("SPI, chip address 0:")
            dump(0, usbi.FORMAT_SPI)
        else:
            addrs = [args.addr] if args.addr is not None else [0x38, 0x39, 0x3A, 0x3B]
            for chip in addrs:
                try:
                    d = usbi.read_bytes(dev, chip, 0xF000, 2, fmt=usbi.FORMAT_I2C, tries=20, timeout=300)
                except Exception as e:  # noqa: BLE001
                    print(f"I2C 0x{chip:02X}: no answer ({e})")
                    continue
                print(f"I2C 0x{chip:02X}: answered, PLL_CTRL0 = 0x{d.hex()}")
                dump(chip, usbi.FORMAT_I2C)
                break
    finally:
        usbi.release_device_lock()


if __name__ == "__main__":
    main()
