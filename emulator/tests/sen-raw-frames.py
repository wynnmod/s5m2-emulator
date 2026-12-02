#!/usr/bin/env python3
"""Exercise the four V3.7 still sensor writers with an encoded DDR-row input."""

import argparse
from pathlib import Path
import struct
import tempfile
import time

from s5m2_qtest import DEFAULT_QEMU, machine


LINES = 2012
DDR_PITCH = 0x3e00
BUS_PITCH = 0x6400
SIZE = DDR_PITCH * LINES
END = 0x423700000  # End of the QTest machine's 512 MiB DDR window.
DEST = END - SIZE - 128
IRQ_REG = 0x0d000214   # GICD_ISPENDR5, architectural INTID 180
IRQ_BIT = 1 << (180 % 32)
PERIOD = 1_000_000_000 // 60
PW = 0x16007000
P2M = 0x16006800
BR = 0x16641000
STRIPS = ((3072, 0, 0, 0x1f80), (3072, 0x17c0, 0x3200, 0x1f81),
          (2952, 0xc00, 0x1800, 0x1f90), (2952, 0x23c0, 0x4a00, 0x1f91))


def configure(q, dst, bus=None):
    if bus is None:
        bus = dst * 2
    for ch, (width, region_x, bus_offset, handle) in enumerate(STRIPS):
        br = BR + ch * 0x400
        region = br + 0x200
        pw = PW + ch * 0x100
        p2m = P2M + ch * 0x100
        for off, val in ((0, 0x2004), (0x18, BUS_PITCH * LINES),
                         (0x1c, BUS_PITCH), (0x28, SIZE), (0x2c, DDR_PITCH),
                         (0x44, LINES << 16 | width), (0x4c, region_x)):
            q(f'writel {region+off:#x} {val:#x}')
        q(f'writeq {region+0x10:#x} {bus:#x}')
        q(f'writeq {region+0x20:#x} {dst:#x}')
        for off, val in ((4, 0), (8, handle), (12, 1), (0, 1)):
            q(f'writel {br+off:#x} {val:#x}')
        for off, val in ((4, 1), (8, 0x300), (12, 0x800), (0x50, 34),
                         (0x14, 0xffff), (0x18, 0xce), (0x58, LINES),
                         (0x5c, width), (0x60, 1), (0x64, 1), (0, 1)):
            q(f'writel {p2m+off:#x} {val:#x}')
        for off in (0x68, 0x70):
            q(f'writeq {p2m+off:#x} 0x8000000000000000')
        for off, val in ((4, 1), (0x0c, 0x203), (0x10, 0x101),
                         (0x80, BUS_PITCH), (0x84, 1)):
            q(f'writel {pw+off:#x} {val:#x}')
        q(f'writeq {pw+0x40:#x} {bus+bus_offset:#x}')
        q(f'writel {pw:#x} 1')


def flags(q):
    return [q(f'readl {PW+ch*0x100+0x20:#x}') for ch in range(4)]


def receive(q):
    q('writel 0x16001538 0xff')
    q('writel 0x16001504 0x4001')
    q('writel 0x16000800 1')


def check(executable, directory):
    path = directory / 'frame.senraw'
    # Number both ends of every row. The full-byte comparison includes padding.
    with path.open('wb') as f:
        for row in range(LINES):
            word = struct.pack('<I', row ^ 0x51af0000)
            f.write(word * (DDR_PITCH // 4 - 1))
            f.write(struct.pack('<I', ~row & 0xffffffff))

    env = {'S5M2_SENSOR_SYNC': '1', 'S5M2_SEN_RAW_FRAME': str(path)}
    with machine(executable, directory, env) as (q, qmp):
        qmp('cont')
        configure(q, DEST)
        q(f'writeb {DEST-1:#x} 0xa7')
        q(f'writeb {DEST:#x} 0x91')
        q(f'writeb {DEST+SIZE:#x} 0x4e')
        q('writel 0x16000800 1')
        q(f'clock_step {PERIOD*2}')
        assert q(f'readb {DEST:#x}') == 0x91 and flags(q) == [0]*4
        # No stream or SG alone is sufficient. With both running, all four
        # address mappings and writers must agree before any byte is visible.
        q('writel 0x16000800 2')
        q('writel 0x16001538 0xff')
        q('writel 0x16001504 0x4001')
        q(f'clock_step {PERIOD*2}')
        assert q(f'readb {DEST:#x}') == 0x91 and flags(q) == [0]*4
        q('writel 0x16000800 1')
        for address, bad, good in (
                (PW + 0x300, 2, 1), (P2M + 0x100, 2, 1),
                (BR + 0x800, 0, 1), (BR + 0xc08, 0x1f80, 0x1f91),
                (BR + 0x22c, DDR_PITCH - 1, DDR_PITCH),
                (BR + 0x648, 1, 0), (P2M + 0x258, LINES - 1, LINES),
                (PW + 0x118, 1, 0), (PW + 0x180, 0, BUS_PITCH),
                (PW + 0x340, 4, (2*DEST + 0x4a00) & 0xffffffff),
                (P2M + 0x78, 1, 0), (BR + 0xa60, 1, 0)):
            q(f'writel {address:#x} {bad:#x}')
            q(f'clock_step {PERIOD*2}')
            assert flags(q) == [0]*4 and q(f'readb {DEST:#x}') == 0x91, hex(address)
            q(f'writel {address:#x} {good:#x}')
        # A complete address mapping that would cross the end of DDR.
        beyond = END - SIZE + 4
        configure(q, beyond)
        q(f'writeb {beyond:#x} 0xa5')
        q(f'clock_step {PERIOD*2}')
        assert q(f'readb {beyond:#x}') == 0xa5 and flags(q) == [0]*4
        configure(q, DEST)

        q(f'clock_step {PERIOD*2}')
        assert flags(q) == [1]*4
        assert not q(f'readl {IRQ_REG:#x}') & IRQ_BIT, 'masked PWF asserted'
        result = directory / 'written'
        qmp('pmemsave', val=DEST, size=SIZE, filename=str(result))
        assert result.read_bytes() == path.read_bytes()
        assert q(f'readb {DEST-1:#x}') == 0xa7 and q(f'readb {DEST+SIZE:#x}') == 0x4e
        for ch in range(4):
            q(f'writel {PW+ch*0x100+0x1c:#x} 0x111')
        assert q(f'readl {IRQ_REG:#x}') & IRQ_BIT
        for ch in range(4):
            q(f'writel {PW+ch*0x100+0x20:#x} 0x110')
        assert flags(q) == [1]*4, 'error bits acknowledged normal completion'
        for ch in range(4):
            q(f'writel {PW+ch*0x100+0x20:#x} 1')
            assert bool(q(f'readl {IRQ_REG:#x}') & IRQ_BIT) == (ch < 3)
        q(f'writeb {DEST:#x} 0x37')
        q(f'clock_step {PERIOD*2}')
        assert q(f'readb {DEST:#x}') == 0x37 and flags(q) == [0]*4, 'duplicated one input'

        # Restarting individual strips must not replay stale paths from the
        # previous still. A complete set can write a second DDR destination.
        second = DEST - SIZE
        configure(q, second)
        q(f'writeb {second:#x} 0x91')
        for ch in range(3):
            q(f'writel {PW+ch*0x100:#x} 2')
            q(f'writel {PW+ch*0x100:#x} 1')
        q(f'clock_step {PERIOD*2}')
        assert q(f'readb {second:#x}') == 0x91 and flags(q) == [0]*4
        q(f'writel {PW+0x300:#x} 2')
        q(f'writel {PW+0x300:#x} 1')
        q(f'clock_step {PERIOD*2}')
        assert flags(q) == [1]*4 and q(f'readl {second:#x}') == 0x51af0000
        assert q(f'readb {DEST:#x}') == 0x37

        qmp('system_reset')
        deadline = time.monotonic() + 5
        while q(f'readl {PW:#x}') != 2 and time.monotonic() < deadline:
            time.sleep(.01)
        assert q(f'readl {PW:#x}') == 2 and flags(q) == [0]*4
        assert q(f'readq {BR + 0x220:#x}') == 0, 'stale conversion on reset'
        # The firmware uses separate NoC master/slave bases. Exercise a
        # relocated physical target under the original V3.7 master window.
        configure(q, DEST, bus=0x91ae34700)
        receive(q)
        q(f'clock_step {PERIOD*2}')
        assert flags(q) == [1]*4 and q(f'readl {DEST:#x}') == 0x51af0000


    for kind in ('short', 'absent'):
        if kind == 'short':
            with path.open('r+b') as f:
                f.truncate(SIZE - 1)
        else:
            del env['S5M2_SEN_RAW_FRAME']
        with machine(executable, directory, env) as (q, qmp):
            qmp('cont')
            configure(q, DEST)
            q(f'writeb {DEST:#x} 0xd2')
            q(f'writel {PW+0x1c:#x} 1')
            receive(q)
            q(f'clock_step {PERIOD*2}')
            assert q(f'readb {DEST:#x}') == 0xd2 and flags(q) == [0]*4, kind
            assert not q(f'readl {IRQ_REG:#x}') & IRQ_BIT


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--qemu', type=Path, default=DEFAULT_QEMU)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        check(args.qemu.resolve(), Path(tmp))
    print('PASS four SEN writers, every encoded DDR row, atomic rejection and INTID 180')
