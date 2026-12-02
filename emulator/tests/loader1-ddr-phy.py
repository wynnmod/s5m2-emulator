#!/usr/bin/env python3
"""Exercise the optional S5M2 DDR PHY mailbox using V3.7 NAND program data."""

import argparse
from hashlib import sha256
from pathlib import Path
import struct
import tempfile

from s5m2_qtest import DEFAULT_QEMU, machine

PHY = 0x10000000
STRIDE = 0x800000
BROADCAST = PHY + 2 * STRIDE
MUX, STATUS, ACK, MAIL, CONTROL = 0xd0000, 0xd0004, 0xd0031, 0xd0032, 0xd0099


def training_script(program):
    _, _, sector, count = struct.unpack_from('<QQII', program, 7 * 32)
    data = program[sector * 512:(sector + count) * 512]
    for page in range(0, len(data), 0x4000):
        offset = page
        while offset < min(page + 0x4000, len(data)):
            word, = struct.unpack_from('<I', data, offset)
            op = word >> 28
            reg = word & 0xfffffff
            if op == 0:
                value, = struct.unpack_from('<I', data, offset + 4)
                yield op, reg, value
                offset += 8
            elif op == 14:
                break
            elif op == 15:
                return
            elif op == 1:
                offset += 12
            elif op in (3, 4, 5, 6, 10, 11):
                yield op, reg, None
                offset += 4
            else:
                raise ValueError(f'Unsupported DDR table opcode {op:#x} at {offset:#x}')


def training_phases(script):
    writes = []
    for op, reg, value in script:
        if op == 0 and (0x50000 <= reg < 0x55000 or reg in (MUX, CONTROL)):
            writes.append((reg, value))
        elif op == 3:
            yield writes
            writes = []


def verify_retention_capture(script, capture):
    table = capture.read_bytes()[0x1c000:0x1e5f8]
    regs = [reg for reg, _, _ in struct.iter_unpack('<IHH', table)]
    assert len(regs) == 1215
    assert regs == [reg for op, reg, _ in script if op == 6]
    print(f'{len(regs)} captured retention CSR addresses match the stock script, SHA-256 {sha256(table).hexdigest()}.')


def verify(q, script):
    def write(base, reg, val):
        q(f'writel {base + 4 * reg:#x} {val:#x}')

    def read(base, reg):
        return q(f'readl {base + 4 * reg:#x}')

    def check_result(base, result):
        assert read(base, STATUS) == 0
        assert read(base, MAIL) == result
        write(base, ACK, 1)  # A high level alone cannot acknowledge a new word.
        assert read(base, STATUS) == 0
        assert read(base, MAIL) == result
        write(base, ACK, 0)
        assert read(base, STATUS) == 1
        write(base, ACK, 1)
        assert read(base, STATUS) == 1

    phases = list(training_phases(script))
    assert len(phases) == 3
    assert read(PHY, STATUS) == 1
    write(BROADCAST, CONTROL, 0)  # Release without a reset/stall sequence.
    q('clock_step 2000')
    assert read(PHY, STATUS) == 1

    for writes in phases:
        for reg, value in writes:
            write(BROADCAST, reg, value)
        assert read(PHY, STATUS) == 1
        q('clock_step 2000')
        check_result(PHY, 7)
        assert read(PHY + STRIDE, STATUS) == 0
        check_result(PHY + STRIDE, 7)

    # Corrupt a single IMEM word on one channel only. The other channel
    # retains the final valid 2D program. Exercise independent result state.
    write(PHY, MUX, 0)
    write(PHY, 0x50001, read(PHY, 0x50001) ^ 1)
    write(PHY, MUX, 1)
    for value in (9, 1, 0):
        write(BROADCAST, CONTROL, value)
    q('clock_step 2000')
    check_result(PHY, 0xff)
    check_result(PHY + STRIDE, 7)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--qemu', type=Path, default=DEFAULT_QEMU)
    parser.add_argument('--program', type=Path, required=True)
    parser.add_argument('--capture', type=Path, help='optional 128 KiB camera SRAM dump from 0x08200000')
    args = parser.parse_args()
    script = list(training_script(args.program.read_bytes()))
    if args.capture:
        verify_retention_capture(script, args.capture)
    with tempfile.TemporaryDirectory(prefix='s5m2-ddr-') as tmp:
        with machine(args.qemu.resolve(), Path(tmp), {'S5M2_LOADER1_DDR': '1'}) as (q, qmp):
            qmp('cont')
            verify(q, script)
    print('Three stock training configurations, independent channels, incomplete ACK and corrupt IMEM checked.')


if __name__ == '__main__':
    main()
