#!/usr/bin/env python3
"""Exercise V3.7's camera clock selection and power-domain requests."""

from pathlib import Path
from tempfile import TemporaryDirectory

from s5m2_qtest import DEFAULT_QEMU, machine


def verify(q, qmp):
    qmp('cont')
    clksel9 = 0x0d152020
    for value, expected in [(0x8a92aaa8, 0x0202aaa0), (0x90000000, 0x12000000),
                            (0x0000000d, 0x12000005), (0x80000000, 0x02000005)]:
        q(f'writel {clksel9:#x} {value:#x}')
        assert q(f'readl {clksel9:#x}') == expected

    pmu = 0x0dfff000
    q(f'writel {pmu + 0x20:#x} 0x300000')
    q(f'writel {pmu:#x} 0xaa01')
    q('clock_step 2000')
    assert q(f'readl {pmu + 0x18:#x}') == 0x300000
    assert q(f'readl {pmu + 0x0c:#x}') == 0x10
    q(f'writel {pmu + 0x40:#x} 0x100000')
    q(f'writel {pmu:#x} 0xaa02')
    q('clock_step 2000')
    assert q(f'readl {pmu + 0x18:#x}') == 0x200000
    assert q(f'readl {pmu + 0x0c:#x}') == 0x30
    q(f'writel {pmu + 0x10:#x} 0x10')
    assert q(f'readl {pmu + 0x0c:#x}') == 0x20
    qmp('system_reset')
    for address in (clksel9, pmu + 0x0c, pmu + 0x18):
        assert q(f'readl {address:#x}') == 0


if __name__ == '__main__':
    with TemporaryDirectory() as directory:
        with machine(DEFAULT_QEMU, Path(directory), {'S5M2_LOADER1_CONTROL': '1'}) as clients:
            verify(*clients)
    print('Camera clock readback, field retention, PMU completion and reset passed.')
