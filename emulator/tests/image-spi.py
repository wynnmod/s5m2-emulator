#!/usr/bin/env python3
"""Exercise the stock IMS transmit-only SPI0 DMA on Milbeaut HDMAC3 channel 0."""
import argparse
from hashlib import sha256
from pathlib import Path
from tempfile import TemporaryDirectory

from s5m2_qtest import DEFAULT_QEMU, machine


SPI = 0x0f000000
DMA = 0x0e130000


def check(q, qmp):
    def write(base, offset, value):
        q(f'writel {base + offset:#x} {value:#x}')

    def read(base, offset):
        return q(f'readl {base + offset:#x}')

    # Two 32-bit IMS commands in the exact byte layout written by the stock app.
    payload = bytes.fromhex('8100020081000504')
    src = 0xa2cf64f8
    pa = 0x416cf64f8
    for i, value in enumerate(payload):
        q(f'writeb {pa + i:#x} {value:#x}')

    for offset, value in ((8, 5), (0xc, 0xc38), (0x10, 0x1f00),
                          (0x18, 1), (0x34, 0xffffff), (0x38, 1), (0x4c, 0x4040)):
        write(SPI, offset, value)
        assert read(SPI, offset) == value
    assert read(SPI, 0x14) & 0x24 == 0x24

    q('writeq 0x140d4710 0x14000000')
    write(DMA, 0, 1 << 31)
    write(DMA, 0x104, 0x29180000)
    write(DMA, 0x110, src)
    write(DMA, 0x118, SPI)
    write(DMA, 0x100, 0x9c000001)
    write(SPI, 0x3c, 1)
    assert read(SPI, 0x24) == 0
    assert read(DMA, 0x100) & (1 << 31)
    # The stock sender explicitly inhibits DIN before sending through DMA.
    write(SPI, 0x10, 0x1f08)
    assert read(DMA, 0x104) >> 16 & 7 == 5
    assert read(DMA, 0x100) & (1 << 31) == 0
    assert read(SPI, 0x24) & 0x10
    assert read(SPI, 0x30) == 0
    assert read(0xd000200, 4 * (321 // 32)) & (1 << (321 % 32))
    assert not read(0xd000200, 4 * (355 // 32)) & (1 << (355 % 32))
    write(SPI, 0x20, 0x10)
    assert read(0xd000200, 4 * (355 // 32)) & (1 << (355 % 32))
    write(SPI, 0x28, 0x10)
    write(DMA, 0x104, 0x29180000)
    assert read(SPI, 0x24) == 0
    assert read(DMA, 0x104) >> 16 & 7 == 0

    # Remap the same DMA address to a second 64 MiB DDR bank.
    other = bytes.fromhex('8100e9808100d960')
    q('writeq 0x140d4710 0x10000000')
    for i, value in enumerate(other):
        q(f'writeb {pa - 0x04000000 + i:#x} {value:#x}')
    write(DMA, 0x100, 0x9c000001)
    assert read(DMA, 0x104) >> 16 & 7 == 5
    write(DMA, 0x104, 0x29180000)
    write(SPI, 0x28, 0x10)
    # Unrelated destinations and out-of-range source spans must never complete.
    write(DMA, 0x118, SPI + 4)
    write(DMA, 0x100, 0x9c000001)
    assert read(SPI, 0x24) == 0
    write(DMA, 0x100, 0)
    write(DMA, 0x110, 0xfffffffc)
    write(DMA, 0x118, SPI)
    write(DMA, 0x100, 0x9c000001)
    assert read(DMA, 0x104) >> 16 & 7 == 0
    qmp('system_reset')
    assert read(SPI, 0x10) == read(DMA, 0x100) == 0
    return [sha256(data).hexdigest() for data in (payload, other)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--qemu', type=Path, default=DEFAULT_QEMU)
    args = parser.parse_args()
    with TemporaryDirectory() as temporary:
        directory = Path(temporary)
        with machine(args.qemu.resolve(), directory,
                     {'S5M2_SENSOR_SYNC': '1', 'S5M2_IMAGE_SPI_TRACE': '1'}) as (q, qmp):
            digests = check(q, qmp)
        messages = (directory / 'qemu.log').read_text()
        assert messages.count('SPI0 CS0 TX') == len(digests)
        for digest in digests:
            assert messages.count(f'SPI0 CS0 TX 8 bytes sha256={digest}') == 1
    print('SPI0 TX DMA payload, register width, IRQs, bounds and reset passed.')


if __name__ == '__main__':
    main()
