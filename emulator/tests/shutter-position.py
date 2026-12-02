#!/usr/bin/env python3
"""Exercise mechanical shutter position GPIOs, masked writes and EXIU edges."""
import argparse
from pathlib import Path
from tempfile import TemporaryDirectory

from s5m2_qtest import DEFAULT_QEMU, machine


POSITION = 0x0d151020
DIRECTION_1 = 0x0d15102c
DIRECTION_2 = 0x0d151038
ENABLE = 0x0d151060
EXIU = 0x0dff3000
HOME = 1 << 2
SENSORS = (1 << 13) | (1 << 14) | HOME
FALLING = 1 << 8
RISING = 1 << 24
TRAVEL_NS = 8_000_000


def check(q, qmp):
    qmp("cont")
    def read(addr):
        return q(f'readl {addr:#x}')

    def write(addr, value):
        q(f'writel {addr:#x} {value:#x}')

    def drive(addr, bit, high):
        write(addr, (1 << (bit + 16)) | (int(high) << bit))

    def elapsed(ns):
        q(f'clock_step {ns}')

    def pending():
        return read(0x0d000200 + 4 * (404 // 32)) & (1 << (404 % 32))

    assert read(POSITION) & SENSORS == HOME
    # The simulated optointerrupters remain inputs across other bank writes.
    drive(POSITION, 5, True)
    assert read(POSITION) & SENSORS == HOME
    write(EXIU + 0x14, RISING)
    write(EXIU + 0x18, FALLING | RISING)
    write(EXIU, ~(FALLING | RISING) & 0xffffffff)
    drive(DIRECTION_1, 3, True)
    elapsed(TRAVEL_NS * 3)
    assert read(POSITION) & SENSORS == HOME
    assert read(EXIU + 8) == 0

    drive(ENABLE, 14, True)
    drive(ENABLE, 3, True)  # A second strobe on the same bank preserves bit 14.
    assert read(ENABLE) & ((1 << 14) | (1 << 3)) == (1 << 14) | (1 << 3)
    assert read(ENABLE) & (1 << 30) == 0
    elapsed(TRAVEL_NS)
    assert read(POSITION) & SENSORS == 0
    assert read(EXIU + 8) == FALLING and pending()
    write(EXIU + 0x10, FALLING)
    assert read(EXIU + 8) == 0

    write(EXIU, 0xffffffff)
    elapsed(TRAVEL_NS * 2)
    assert read(POSITION) & SENSORS == HOME
    assert read(EXIU + 8) == RISING and not pending()
    write(EXIU, ~RISING & 0xffffffff)
    assert pending()
    write(EXIU + 0x10, RISING)
    assert read(EXIU + 8) == 0

    # Braking and disabling the motor cancel a pending transit.
    drive(ENABLE, 14, False)
    drive(ENABLE, 14, True)
    drive(DIRECTION_2, 4, True)
    elapsed(TRAVEL_NS * 3)
    assert read(EXIU + 8) == 0 and read(POSITION) & SENSORS == HOME
    drive(DIRECTION_2, 4, False)
    drive(ENABLE, 14, False)
    elapsed(TRAVEL_NS * 3)
    assert read(EXIU + 8) == 0
    drive(ENABLE, 14, True)
    elapsed(TRAVEL_NS)
    assert read(POSITION) & SENSORS == 0
    # A level input remains asserted across write-one-to-clear until released.
    write(EXIU + 0x18, 0)
    write(EXIU + 0x14, RISING)
    assert read(EXIU + 8) == FALLING
    write(EXIU + 0x10, FALLING)
    assert read(EXIU + 8) == FALLING
    elapsed(TRAVEL_NS * 2)
    assert read(EXIU + 8) == RISING
    qmp('system_reset')
    elapsed(TRAVEL_NS * 3)
    assert read(POSITION) & SENSORS == HOME and read(EXIU + 8) == 0

    # GPIO215/216 hold the front and rear curtains independently after winding.
    curtains = 0x0c86f000
    contacts = (1 << 13) | (1 << 14)
    edges = 0x00030003
    write(curtains + 0x14, 0x00030000)
    write(curtains + 0x18, edges)
    write(curtains, ~edges & 0xffffffff)
    drive(DIRECTION_2, 7, True)
    drive(DIRECTION_2, 8, True)
    assert read(POSITION) & contacts == 0
    drive(DIRECTION_1, 3, True)
    drive(ENABLE, 14, True)
    front, rear = 1 << 13, 1 << 14
    elapsed(TRAVEL_NS)
    assert read(POSITION) & SENSORS == 0 and read(curtains + 8) == 0
    elapsed(TRAVEL_NS)
    assert read(POSITION) & SENSORS == front
    elapsed(TRAVEL_NS)
    assert read(POSITION) & SENSORS == front | HOME
    assert read(curtains + 8) == 1 << 16
    gic = 0x0d000200 + 4 * (91 // 32)
    assert read(gic) & (1 << (91 % 32))
    write(curtains + 0x10, 1 << 16)
    drive(DIRECTION_2, 7, False)
    assert read(POSITION) & SENSORS == HOME and read(curtains + 8) == 1
    drive(DIRECTION_2, 8, False)
    assert read(POSITION) & SENSORS == rear | HOME
    assert read(curtains + 8) == (1 << 17) | 1
    assert read(gic) & (1 << (92 % 32))
    write(curtains + 0x10, edges)
    drive(ENABLE, 14, False)
    drive(ENABLE, 14, True)
    elapsed(TRAVEL_NS * 3)
    assert read(POSITION) & SENSORS == HOME
    assert read(curtains + 8) == 2


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--qemu', type=Path, default=DEFAULT_QEMU)
    args = parser.parse_args()
    with TemporaryDirectory() as temporary:
        with machine(args.qemu.resolve(), Path(temporary), {'S5M2_KEYS': '1'}) as clients:
            check(*clients)
    print('Shutter home, motor drive, travel, GPIO inputs and EXIU edges passed.')


if __name__ == '__main__':
    main()
