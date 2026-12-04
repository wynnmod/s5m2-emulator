#!/usr/bin/env python3
"""Check NAND writeback, thread status and the physical interrupt line."""

import argparse
from pathlib import Path
import tempfile

from s5m2_qtest import DEFAULT_QEMU, machine

NAND_SIZE = 0x20000 * 2112
RAW_BLOCK = 64 * 2112
WORD = 0x12345678
SHARED_COMMEM = 0x4ac000000


def check(q):
    # Program a page using the on-chip DMA buffer.
    q(f'writel 0x18000000 {WORD}')
    q('writel 0x19800008 0x18000000')
    q('writel 0x19800400 1')
    q('writel 0x19800404 0x00040000')
    q('writel 0x19800000 0x40202100')
    # Erase the next physical block.
    q('writel 0x19800004 64')
    q('writel 0x19800000 0x40001000')
    q('writel 0x19800004 0')
    q('writel 0x19800000 0x40202200')
    assert q('readl 0x18000000') == WORD


def check_interrupts(q):
    # Stock RTOS acknowledges all thread events before its first page scan.
    for status in (0x19800128, 0x19800138, 0x1980014c):
        q(f'writel {status:#x} 0xffffffff')
        assert q(f'readl {status:#x}') == 0, f'W1C set status at {status:#x}'
    q('writel 0x19800114 0x80000000')  # Global interrupt enable.
    q('writel 0x19800130 0x6')  # Only errors on threads 1 and 2 can interrupt.
    q('writel 0x19800154 0')

    def irq_pending():
        return bool(q('readl 0x0d00021c') & 0x80)  # GICD ISPENDR7, INTID 231.

    q('writel 0x19800000 0x40202200')  # Valid read on thread 0.
    assert q('readl 0x19800014') == 0x8000
    assert q('readl 0x19800128') == q('readl 0x1980014c') == 0
    assert q('readl 0x19800138') == 1 and not irq_pending()
    q('writel 0x19800154 1')
    assert irq_pending(), 'unmasking the completed read did not assert the IRQ'
    q('writel 0x19800138 1')
    assert not irq_pending(), 'acknowledging the read did not release the IRQ'
    q('writel 0x19800154 0')

    # DMA address zero is outside the controller windows, so both reads fail.
    q('writel 0x19800008 0')
    for thread in (1, 2):
        q(f'writel 0x19800000 {0x40202200 | (thread << 24):#x}')
        q(f'writel 0x19800010 {thread}')
        assert q('readl 0x19800014') == 0xc000
    assert q('readl 0x19800128') == q('readl 0x19800138') == 0x6
    assert irq_pending(), 'thread errors must interrupt with completion IRQs masked'
    q('writel 0x19800138 0x6')
    q('writel 0x19800128 0x2')
    assert q('readl 0x19800128') == 0x4 and irq_pending()
    q('writel 0x19800128 0x4')
    assert q('readl 0x19800128') == 0 and not irq_pending()


def check_power_cycle(q, record, writable):
    q('writel 0x0d152200 0x100')
    q('writel 0x0d154024 1')
    assert not record.exists(), 'power cycle before APU standby'
    q('writel 0x1e00402c 1')
    q('writel 0x0d152204 1')
    q('writel 0x0d154024 1')
    assert not record.exists(), 'power cycle for a different mailbox request'
    q('writel 0x0d152204 0')
    q('writel 0x0d154024 1')
    assert record.exists() == writable


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--qemu', type=Path, default=DEFAULT_QEMU)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as temp:
        directory = Path(temp)
        rtos = directory / 'rtos.bin'
        rtos.write_bytes(b'\x00')
        record = directory / 'guest-reset'
        # Camera UI RAM covers shared_commem; with 512 MiB it needs a RAM tail.
        for writable, ram_size in ((False, '512M'), (True, '4041M')):
            nand = directory / 'nand.raw'
            with nand.open('wb') as stream:
                stream.write(b'\xff' * RAW_BLOCK + b'\x00' * RAW_BLOCK)
                stream.truncate(NAND_SIZE)
            env = {'S5M2_NAND_RAW': str(nand), 'S5M2_NAND_CMD': '1',
                   'S5M2_RTOS': str(rtos), 'S5M2_EXTRA_MEM': '1',
                   'S5M2_PROGRESS_TRACE': '1',
                   'S5M2_NAND_REBOOT_OUT': str(record)}
            if writable:
                env['S5M2_NAND_WRITEBACK'] = '1'
            with machine(args.qemu.resolve(), directory, env, ram_size=ram_size) as (q, qmp):
                q(f'writel {SHARED_COMMEM:#x} {WORD:#x}')
                check(q)
                check_interrupts(q)
                check_power_cycle(q, record, writable)
                qmp('quit')
            assert 'COMMEM #1 | 78 56 34 12 ' in (directory / 'qemu.log').read_text()
            with nand.open('rb') as stream:
                assert stream.read(4) == (WORD.to_bytes(4, 'little') if writable else b'\xff' * 4)
                stream.seek(RAW_BLOCK)
                assert stream.read(RAW_BLOCK) == bytes([255 if writable else 0]) * RAW_BLOCK
    print('NAND writeback, IRQs, snapshots and guest power cycle OK')


if __name__ == '__main__':
    main()
