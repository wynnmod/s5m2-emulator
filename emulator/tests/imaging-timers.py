#!/usr/bin/env python3
"""Verify the V3.7 camera-service timer configurations at their physical registers."""

from pathlib import Path
from tempfile import TemporaryDirectory

from s5m2_qtest import DEFAULT_QEMU, machine


def verify(q, qmp):
    qmp('cont')
    base = 0x0e000000
    for channel, select, cycles in ((1, 0, 27000), (2, 1, 6750), (3, 2, 16875),
                                   (4, 2, 16875), (5, 2, 16875), (6, 2, 16875),
                                   (7, 0, 270000)):
        reg = base + 16 * channel
        intid = 247 + channel
        pending = 0x0d000200 + 4 * (intid // 32)
        bit = 1 << (intid % 32)
        duration = 1000000 if channel in (1, 2) else 10000000
        config = select << 10 | 0x1000
        q(f'writel {reg + 8:#x} {cycles - 1:#x}')
        q(f'writel {reg:#x} {config | 0xb:#x}')
        assert q(f'readl {reg + 4:#x}') == cycles - 1
        q(f'clock_step {duration - 1}')
        assert not q(f'readl {pending:#x}') & bit
        q('clock_step 1')
        assert q(f'readl {reg:#x}') & 4
        assert q(f'readl {reg + 4:#x}') == 0xffffffff
        assert q(f'readl {pending:#x}') & bit
        q(f'writel {reg:#x} {config:#x}')
        q(f'writel {pending + 0x80:#x} {bit:#x}')
        assert not q(f'readl {pending:#x}') & bit

    q(f'writel {base + 0x38:#x} 16874')
    q(f'writel {base + 0x30:#x} 0x181b')
    q('clock_step 10000000')
    assert q(f'readl {base + 0x30:#x}') & 4
    q(f'writel {base + 0x30:#x} 0x181a')
    q('clock_step 10000000')
    assert q(f'readl {base + 0x30:#x}') & 4
    qmp('system_reset')
    q('clock_step 20000000')
    for channel in range(1, 8):
        assert all(q(f'readl {base + 16 * channel + offset:#x}') == 0
                   for offset in (0, 4, 8, 12))


if __name__ == '__main__':
    with TemporaryDirectory() as directory:
        with machine(DEFAULT_QEMU, Path(directory)) as clients:
            verify(*clients)
    print('Camera timer divisors, one-shot interrupts, periodic reload and cold reset passed.')
