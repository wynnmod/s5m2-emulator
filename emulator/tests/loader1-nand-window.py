#!/usr/bin/env python3
"""Exercise stock Loader1's banked NAND DMA and its unbanked SRAM path."""

import argparse
from pathlib import Path
import tempfile

from s5m2_qtest import DEFAULT_QEMU, machine


WINDOW = 0x140400b0
BANK = 0x80000000
BUS = 0x80006000
LOWER = 0x400006000
UPPER = LOWER + BANK
SRAM = 0x0821c400
NFC = 0x19800000
READ = 0x40202200
PROGRAM = 0x40202100


def check(q, qmp):
    def command(op, page, dma):
        q(f'writel {NFC + 4:#x} {page}')
        q(f'writel {NFC + 8:#x} {dma:#x}')
        q(f'writel {NFC:#x} {op:#x}')
        return q(f'readl {NFC + 0x14:#x}')

    q(f'writel {NFC + 0x400:#x} 1')
    q(f'writel {NFC + 0x404:#x} 0x40000')
    low_word, high_word = 0xa1b2c3d4, 0x55667788
    q(f'writel {LOWER:#x} {low_word:#x}')
    q(f'writel {UPPER:#x} {high_word:#x}')
    assert q(f'readq {WINDOW:#x}') == 0
    assert command(PROGRAM, 0, BUS) == 0x8000
    q(f'writeq {WINDOW:#x} {BANK | 0x3f:#x}')
    assert command(PROGRAM, 1, BUS) == 0x8000

    q(f'writel {LOWER:#x} 0')
    q(f'writel {UPPER:#x} 0')
    assert command(READ, 1, BUS) == 0x8000
    assert q(f'readl {UPPER:#x}') == high_word
    assert q(f'readl {LOWER:#x}') == 0
    assert command(READ, 0, SRAM) == 0x8000
    assert q(f'readl {SRAM:#x}') == low_word

    qmp('system_reset')
    assert q(f'readq {WINDOW:#x}') == 0
    assert command(READ, 0, BUS) == 0x8000
    assert q(f'readl {LOWER:#x}') == low_word
    assert q(f'readl {UPPER:#x}') == high_word


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--qemu', type=Path, default=DEFAULT_QEMU)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='s5m2-nand-window-') as tmp:
        directory = Path(tmp)
        nand = directory / 'nand.raw'
        with nand.open('wb') as stream:
            stream.write(b'\xff' * (2 * 2112))
            stream.truncate(0x20000 * 2112)
        env = {'S5M2_NAND_CMD': '1', 'S5M2_NAND_RAW': str(nand),
               'S5M2_LOADER1_BOARD': '1'}
        with machine(args.qemu.resolve(), directory, env, ram_size='2048M') as (q, qmp):
            check(q, qmp)
    print('NAND reads and programs isolated across 2 GiB banks; SRAM and reset checked.')


if __name__ == '__main__':
    main()
