#!/usr/bin/env python3
"""Exercise the stabilizer APU shared-memory queues used by Loader1 V3.7."""

import argparse
from pathlib import Path
import tempfile
import time

from s5m2_qtest import DEFAULT_QEMU, machine


def check(q, qmp):
    tx = 0x1e014e50
    rx = tx + 0x208

    def submit(sequence, op, arg=0):
        address = tx + (sequence % 64) * 8
        q(f'writeq {address:#x} {op | (arg << 16):#x}')
        q(f'writel {tx + 0x200:#x} {sequence + 1}')

    submit(0, 0x22)
    assert q(f'readl {tx + 0x204:#x}') == 0
    q('writel 0x1e004004 1')
    assert q(f'readq {rx:#x}') == 0x22
    assert q(f'readl {tx + 0x204:#x}') == 1
    submit(1, 0xa2, 1)
    submit(2, 0x22)
    assert q(f'readq {rx + 8:#x}') == 0x30022
    assert q('readw 0x1e015260') == 0
    submit(3, 0x23)
    assert q(f'readq {rx + 16:#x}') == 0x23
    assert q('readw 0x1e015260') == 1
    for sequence in range(4, 65):
        submit(sequence, 0x21)
    assert q(f'readl {rx + 0x200:#x}') == 63
    assert q(f'readl {tx + 0x204:#x}') == 64
    q(f'writel {rx + 0x204:#x} 63')
    assert q(f'readl {rx + 0x200:#x}') == 64
    assert q(f'readl {tx + 0x204:#x}') == 65
    assert q(f'readq {rx + 63 * 8:#x}') == 0x21
    submit(65, 0xa2, 0)
    submit(66, 0x22)
    assert q(f'readq {rx:#x}') == 0x22
    submit(67, 0x26)
    assert q(f'readq {rx + 8:#x}') == 0x02000026

    assert q('readl 0x0df8003c') & 8 == 0
    q('writel 0x1e00402c 1')
    assert q('readl 0x0df8003c') & 8 == 8
    q('writel 0x1e00402c 0')
    assert q('readl 0x0df8003c') & 8 == 0
    q('writel 0x1e00402c 1')
    qmp('system_reset')
    deadline = time.monotonic() + 5
    while q(f'readl {tx + 0x200:#x}') and time.monotonic() < deadline:
        time.sleep(.02)
    assert q(f'readq {tx + 0x200:#x}') == q(f'readq {rx + 0x200:#x}') == 0
    assert q('readl 0x0df8003c') & 8 == 0
    assert q('readw 0x1e015260') == 0
    submit(0, 0x22)
    assert q(f'readl {tx + 0x204:#x}') == 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--qemu', type=Path, default=DEFAULT_QEMU)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='s5m2-bis-', dir='/tmp') as tmp:
        with machine(args.qemu.resolve(), Path(tmp), {'S5M2_BIS_SPI': '1'}) as clients:
            check(*clients)
    print('PASS: stabilizer queues, standby acknowledgement and reset.')


if __name__ == '__main__':
    main()
