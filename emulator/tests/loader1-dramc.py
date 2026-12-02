#!/usr/bin/env python3
"""Check Loader1's broadcast DRAM controller and its four independent channels."""

import argparse
from pathlib import Path
import tempfile

from s5m2_qtest import DEFAULT_QEMU, machine


def verify(q, qmp):
    channels = [0x11800000 + i * 0x800000 for i in range(4)]
    broadcast = 0x13800000

    def write(base, off, value):
        q(f'writel {base + off:#x} {value:#x}')

    def read_all(off):
        return [q(f'readl {base + off:#x}') for base in channels]

    write(broadcast, 0x7700, 0x100)
    assert read_all(0x7900) == [0x100] * 4
    q('clock_step 2000')
    assert read_all(0x7900) == [0] * 4

    # The access request must follow the control write. Check one channel
    # independently, then use the sequence issued by Loader1 on the others.
    write(broadcast, 0x7800, 0x100)
    q('clock_step 2000')
    assert read_all(0x7940) == [0] * 4
    write(channels[1], 0x7450, 0x80000000)
    write(broadcast, 0x7800, 0x100)
    q('clock_step 2000')
    assert read_all(0x7940) == [0, 0x10, 0, 0]
    write(broadcast, 0x7450, 0x80000000)
    write(broadcast, 0x7800, 0x100)
    q('clock_step 2000')
    assert read_all(0x7940) == [0x10] * 4

    write(broadcast, 0x7458, 0x80010000)
    q('clock_step 2000')
    assert read_all(0x7458) == [0x80010001] * 4
    write(broadcast, 0x7458, 0x80000000)
    write(broadcast, 0x7800, 0x200)
    q('clock_step 2000')
    assert read_all(0x7458) == [0x80000000] * 4
    assert read_all(0x7940) == [0] * 4

    write(channels[3], 0x7580, 0x9700880d)
    assert read_all(0x7948) == [0, 0, 0, 1]
    q('clock_step 2000')
    assert read_all(0x7948) == [0] * 4
    write(broadcast, 0x7800, 0x100)
    qmp('system_reset')
    q('clock_step 2000')
    assert read_all(0x7450) == [0] * 4
    assert read_all(0x7940) == [0] * 4


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--qemu', type=Path, default=DEFAULT_QEMU)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='s5m2-dramc-') as td:
        with machine(args.qemu.resolve(), Path(td), {'S5M2_LOADER1_DDR': '1'}) as (q, qmp):
            qmp('cont')
            verify(q, qmp)
    print('Four DRAM channels passed initialization, access, command and reset checks.')


if __name__ == '__main__':
    main()
