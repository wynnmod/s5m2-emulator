#!/usr/bin/env python3
"""Exercise the native V3.7 AE/AWB block-monitor DMA and interrupt."""

import argparse
from pathlib import Path
import struct
import tempfile

from s5m2_qtest import DEFAULT_QEMU, machine


AE = 0x16026000
PW = 0x16026a00
PERIOD = 1_000_000_000 // 60
END = 0x423700000  # 512 MiB QTest machine
LENGTH = 48 * 36 * 16
IRQ = 1 << (199 % 32)


def configure(q, unit, destination):
    offset = unit * 0x100
    ctrl, rows, cols = (0x121, 36, 48) if unit == 0 else (0x102, 64, 64)
    for address, value in ((AE + 4, ctrl), (AE + 0x28, rows), (AE + 0x2c, cols),
                           (AE + 0xc8, 1), (PW + 4, 1), (PW + 0x10, 1),
                           (PW + 0x84, 1)):
        q(f'writel {address + offset:#x} {value:#x}')
    q(f'writeq {PW + 0x40 + offset:#x} {destination:#x}')
    q(f'writel {PW + offset:#x} 1')
    q(f'writel {AE + offset:#x} 1')


def check(executable, directory):
    # These native input records exercise all four little-endian words.
    records = b''.join(struct.pack('<4I', i, 9*i, 23*i, 51*i) for i in range(48*36))
    data = directory / 'unit0.bm'
    data.write_bytes(records)
    with machine(executable, directory, {'S5M2_ISP_EXPERIMENTAL': '1', 'S5M2_SENSOR_SYNC': '1',
                                         'S5M2_STAT_BM0': str(data)}) as (q, qmp):
        qmp('cont')
        dst = END - LENGTH
        configure(q, 0, dst)
        configure(q, 1, dst - 2*LENGTH)
        q(f'writeb {dst - 1:#x} 0xee')
        q(f'writeb {dst:#x} 0xa7')
        q(f'writeb {dst - 2*LENGTH:#x} 0xff')
        q(f'writel {PW + 0x20:#x} 0x111')
        q(f'writel {AE + 0xc4:#x} 1')
        assert q(f'readl {PW + 0x20:#x}') == q(f'readl {AE + 0xc4:#x}') == 0
        q(f'clock_step {PERIOD * 2}')
        assert q(f'readb {dst:#x}') == 0xa7, 'DMA ran with SG stopped'
        q('writel 0x16000800 1')
        q(f'clock_step {PERIOD - 1}')
        assert q(f'readb {dst:#x}') == 0xa7
        q('clock_step 1')
        assert q(f'readl {PW + 0x20:#x}') == 1
        assert not q('readl 0xd000218') & IRQ, 'masked IRQ asserted'
        dump = directory / 'readback'
        qmp('pmemsave', val=dst, size=LENGTH, filename=str(dump))
        assert dump.read_bytes() == records
        assert q(f'readb {dst - 1:#x}') == 0xee
        assert q(f'readb {dst - 2*LENGTH:#x}') == 0xff, 'unit 1 has no input'
        assert q(f'readl {PW + 0x120:#x}') == 0
        q(f'writel {PW + 0x1c:#x} 0x111')
        assert q('readl 0xd000098') & IRQ and q('readl 0xd000218') & IRQ
        q(f'writel {PW + 0x20:#x} 0x110')
        assert q(f'readl {PW + 0x20:#x}') == 1
        q(f'writel {PW + 0x20:#x} 1')
        assert not q('readl 0xd000218') & IRQ
        # A partial write across the end of DRAM must not report completion.
        q(f'writeq {PW + 0x40:#x} {dst + 16:#x}')
        q(f'writeb {dst + 16:#x} 0xa7')
        q(f'clock_step {PERIOD}')
        assert q(f'readb {dst + 16:#x}') == 0xa7 and q(f'readl {PW + 0x20:#x}') == 0
        q(f'writeq {PW + 0x40:#x} {dst:#x}')
        q(f'writel {AE + 0x2c:#x} 64')
        q(f'clock_step {PERIOD}')
        assert q(f'readl {PW + 0x20:#x}') == 0, 'unsupported grid reported completion'
        q(f'writel {AE + 0x2c:#x} 48')
        q(f'writel {PW:#x} 2')
        q(f'clock_step {PERIOD}')
        assert q(f'readl {PW + 0x20:#x}') == 0, 'stopped writer completed'

    # The active second unit has 64 blocks per line and also appends 256 B of
    # AEBM per line. Keep the records and trailing part of each row distinct.
    second = b''.join(bytes([row]) * 1024 + bytes([255 - row]) * 256 for row in range(64))
    data.write_bytes(second)
    with machine(executable, directory, {'S5M2_ISP_EXPERIMENTAL': '1', 'S5M2_SENSOR_SYNC': '1',
                                         'S5M2_STAT_BM1': str(data)}) as (q, qmp):
        qmp('cont')
        dst = END - len(second)
        configure(q, 1, dst)
        q(f'writel {PW + 0x11c:#x} 1')
        q('writel 0x16000800 1')
        q(f'clock_step {PERIOD}')
        qmp('pmemsave', val=dst, size=len(second), filename=str(dump))
        assert dump.read_bytes() == second
        assert q(f'readl {PW + 0x120:#x}') == 1 and q('readl 0xd000218') & IRQ
        q(f'writel {PW + 0x20:#x} 1')
        assert q('readl 0xd000218') & IRQ, 'unit 0 cleared unit 1'
        q(f'writel {PW + 0x120:#x} 1')
        assert not q('readl 0xd000218') & IRQ


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--qemu', type=Path, default=DEFAULT_QEMU)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        check(args.qemu.resolve(), Path(tmp))
    print('PASS native 48x36 BM and 64x64 BM+AEBM DMA, masked/W1C INTID 199 and negative controls')
