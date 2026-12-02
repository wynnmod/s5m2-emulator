#!/usr/bin/env python3
"""Check V3.7 TDNR replay, guest DMA boundaries and the native completion IRQs."""

import argparse
from pathlib import Path
import random
import tempfile
import time

from s5m2_qtest import DEFAULT_QEMU, machine


TDNR = 0x162c0000
DDR_END = 0x423700000  # s5m2_qtest.machine maps 512 MiB at 0x403700000.
LARGE = (3004, 1688, 2304)
SMALL = (1284, 860, 1280)
COLD_START = (1284, 724, 1280)
PERIOD_NS = 1_000_000_000 // 60
SENTINEL = 0xb9


def write_reg(q, pipe, offset, value):
    q(f'writel {TDNR + 0x1000 * pipe + offset:#x} {value:#x}')


def status(q, pipe):
    return q(f'readl {TDNR + 0x1000 * pipe + 0x10:#x}')


def configure(q, pipe, shape, y, c):
    width, height, pitch = shape
    for reg, value in ((0x40, 0x111), (0x44, 0x10011), (0x48, height << 16 | width)):
        write_reg(q, pipe, reg, value)
    for reg, address in ((0x160, y), (0x168, c), (0x170, 0)):
        q(f'writeq {TDNR + 0x1000 * pipe + reg:#x} {2 * address:#x}')
    write_reg(q, pipe, 0x180, (2 * pitch << 16) | (2 * pitch))
    write_reg(q, pipe, 0x184, 0)


def enable_vd(q):
    q('writel 0x16000160 1')
    q('writel 0x16000800 1')


def expect_memory(qmp, dump, address, expected):
    qmp('pmemsave', val=address, size=len(expected), filename=str(dump))
    assert dump.read_bytes() == expected, f'DMA memory mismatch at {address:#x}'


def check_frames(q, qmp, dump, fixtures):
    first = (0x405000000, 0x406000000)
    length = SMALL[1] * SMALL[2]
    second = (0x407000000, DDR_END - length)
    following = (0x408000000, 0x409000000)
    for pair, shape in ((first, LARGE), (second, SMALL), (following, COLD_START)):
        length = shape[1] * shape[2]
        for address in pair:
            q(f'writeb {address - 1:#x} {SENTINEL}')
            q(f'writeb {address:#x} {SENTINEL}')
            if address + length < DDR_END:
                q(f'writeb {address + length:#x} {SENTINEL}')

    configure(q, 0, LARGE, *first)
    configure(q, 1, SMALL, *second)
    write_reg(q, 1, 0x0c, 1)  # Pipe 0 starts with its IRQ masked.
    for pipe in (0, 1):
        write_reg(q, pipe, 4, 1)
    configure(q, 0, COLD_START, *following)
    q(f'clock_step {PERIOD_NS * 2}')
    assert (status(q, 0), status(q, 1)) == (0, 0)
    assert all(q(f'readb {a:#x}') == SENTINEL for a in first + second + following)

    enable_vd(q)
    q(f'clock_step {PERIOD_NS - 1}')
    assert q(f'readb {first[0]:#x}') == SENTINEL
    q('clock_step 1')
    assert (status(q, 0), status(q, 1)) == (1, 1)
    irq0, irq1 = 1 << (206 % 32), 1 << (207 % 32)
    mask = irq0 | irq1
    assert q('readl 0xd000218') & mask == irq1, 'wrong IRQ or masked pipe asserted'
    write_reg(q, 0, 0x0c, 1)
    assert q('readl 0xd000098') & mask == mask, 'INTID 206/207 must be in Group 1'
    assert q('readl 0xd000218') & mask == mask, 'late unmask lost the completion IRQ'
    for pair, shape in ((first, LARGE), (second, SMALL)):
        for addr, plane in zip(pair, fixtures[shape]):
            expect_memory(qmp, dump, addr, plane)
            assert q(f'readb {addr - 1:#x}') == SENTINEL
            if addr + len(plane) < DDR_END:
                assert q(f'readb {addr + len(plane):#x}') == SENTINEL
    assert all(q(f'readb {a:#x}') == SENTINEL for a in following), 'queue ran early'
    write_reg(q, 0, 0x10, 0x10)
    assert status(q, 0) == 1, 'unrelated W1C cleared bit 0'
    write_reg(q, 1, 0x10, 1)
    assert (status(q, 0), status(q, 1)) == (1, 0)
    assert q('readl 0xd000218') & mask == irq0, 'pipe 1 W1C affected pipe 0'
    write_reg(q, 0, 0x10, 1)
    q(f'clock_step {PERIOD_NS}')
    assert (status(q, 0), status(q, 1)) == (1, 0)
    for addr, plane in zip(following, fixtures[COLD_START]):
        expect_memory(qmp, dump, addr, plane)
        q(f'writeb {addr:#x} {SENTINEL}')
    write_reg(q, 0, 0x10, 1)
    q(f'writeq {TDNR + 0x160:#x} {2 * first[0]:#x}')
    write_reg(q, 0, 0x184, 0)  # One plane does not form a new frame descriptor.
    q(f'clock_step {PERIOD_NS * 3}')
    assert (status(q, 0), status(q, 1)) == (0, 0), 'unsolicited completion'
    assert q('readl 0xd000218') & mask == 0
    assert all(q(f'readb {a:#x}') == SENTINEL for a in following), 'frame repeated'

    for reg, addr in zip((0x160, 0x168), following):
        q(f'writeq {TDNR + reg:#x} {2 * addr:#x}')
    write_reg(q, 0, 0x184, 0)
    q(f'clock_step {PERIOD_NS}')
    assert status(q, 0) == 0, 'incomplete pitch update queued DMA'
    write_reg(q, 0, 4, 1)
    q(f'clock_step {PERIOD_NS}')
    assert status(q, 0) == 0, 'repeated START duplicated an active request'
    assert all(q(f'readb {a:#x}') == SENTINEL for a in following)

    configure(q, 0, SMALL, *second)
    qmp('system_reset')
    deadline = time.monotonic() + 5
    while q(f'readl {TDNR + 4:#x}') != 2 and time.monotonic() < deadline:
        time.sleep(.02)
    assert q(f'readl {TDNR + 4:#x}') == 2
    enable_vd(q)
    q(f'writeb {second[0]:#x} {SENTINEL}')
    q(f'clock_step {PERIOD_NS}')
    assert (status(q, 0), status(q, 1)) == (0, 0)
    assert q(f'readb {second[0]:#x}') == SENTINEL, 'reset left queued DMA active'


def check_rejected(q, qmp, dump):
    y, c = 0x410000000, 0x412000000
    length = SMALL[1] * SMALL[2]
    untouched = bytes([SENTINEL]) * length
    for a in (y, c, DDR_END - length):
        q(f'memset {a:#x} {length} {SENTINEL}')
    for label, first, second, override in (
        ('overlap', y, y + 32, None),
        ('short chroma map', y, DDR_END - length + 32, None),
        ('short luma map', DDR_END - length + 32, c, None),
        ('odd bus address', y, c, (0x160, ((y * 2) & 0xffffffff) | 1)),
        ('truncated bus address', y, c, (0x16c, 0)),
        ('wrong width', y, c, (0x48, SMALL[1] << 16 | SMALL[0] - 1)),
        ('wrong pitch', y, c, (0x180, (SMALL[2] * 2 << 16) | SMALL[2])),
        ('third plane enabled', y, c, (0x184, 128)),
        ('third plane address', y, c, (0x170, 0x1000)),
        ('wrong mode', y, c, (0x44, 0)),
    ):
        write_reg(q, 0, 4, 0)
        configure(q, 0, SMALL, first, second)
        if override:
            write_reg(q, 0, *override)
        write_reg(q, 0, 4, 1)
        q(f'clock_step {PERIOD_NS}')
        assert status(q, 0) == 0, f'{label} raised a completion'
        for a in (y, c, DDR_END - length):
            expect_memory(qmp, dump, a, untouched)


def check_missing_frame(q, shape):
    y, c = 0x405000000, 0x406000000
    for addr in (y, c):
        q(f'writeb {addr:#x} {SENTINEL}')
    configure(q, 0, shape, y, c)
    write_reg(q, 0, 4, 1)
    q(f'clock_step {PERIOD_NS}')
    assert status(q, 0) == 0, 'missing input raised a completion'
    assert all(q(f'readb {addr:#x}') == SENTINEL for addr in (y, c))


def check_vmi(q, qmp, has_input):
    period = 5000 * 1000 // 96
    # A 100-line frame with 50 clocks per line. The SET strobe latches
    # each compare position, including when the staging addresses later change.
    def flags():
        return q('readl 0x16000100')

    def irq():
        return bool(q('readl 0xd000214') & (1 << (181 % 32)))

    for address, value in ((0x16000818, 99), (0x16000828, 50),
                           (0x16000130, 0x003c0014), (0x16000140, 25),
                           (0x16000108, 1), (0x1600010c, 1), (0x16000130, 0),
                           (0x160000f8, 0x11), (0x16000800, 1)):
        q(f'writel {address:#x} {value:#x}')
    q(f'clock_step {period}')  # Begin a frame without enabling an SG IRQ.
    first = 1025 * 1000 // 96
    second = 3000 * 1000 // 96
    q(f'clock_step {first - 1}')
    assert flags() == 0, 'VMI fired before the programmed column'
    q('clock_step 1')
    assert flags() == int(has_input) and irq() == has_input
    if not has_input:
        q(f'clock_step {period}')
        assert flags() == 0
        return

    q('writel 0x160000f8 0x10')
    assert flags() == 1 and not irq()
    q('writel 0x160000f8 0x11')
    assert irq()
    q(f'clock_step {second - first - 1}')
    assert flags() == 1
    q('clock_step 1')
    assert flags() == 0x11
    q('writel 0x16000100 1')
    assert flags() == 0x10 and irq()
    q('writel 0x16000100 0x10')
    assert flags() == 0 and not irq()

    q('writel 0x160000f8 0x10')
    q(f'clock_step {period - second}')
    q(f'clock_step {first + 1}')
    assert flags() == 0, 'disabled comparator fired'
    q('writel 0x160000f8 0x11')
    q('writel 0x16000800 0')
    q(f'clock_step {period}')
    assert flags() == 0, 'stop left a comparator active'
    q('writel 0x16000130 0x00640064')  # Both marks outside the frame.
    q('writel 0x16000108 1')
    q('writel 0x1600010c 1')
    q('writel 0x16000800 1')
    q(f'clock_step {period}')
    q(f'clock_step {period - 1}')
    assert flags() == 0
    q('writel 0x16000130 0x003c0014')
    q('writel 0x16000108 1')
    q('writel 0x1600010c 1')
    q('clock_step 1')
    qmp('system_reset')
    deadline = time.monotonic() + 5
    while q('readl 0x160000f8') and time.monotonic() < deadline:
        time.sleep(.02)
    assert q('readl 0x160000f8') == 0
    q(f'clock_step {period}')
    assert flags() == 0 and not irq()


def check_sensor_link(q, qmp):
    # Neither TDNR replay nor a statistics file is attached. Receiver 0's
    # stream and eight data lanes gate the VMI frame comparison by themselves.
    period = 5000 * 1000 // 96
    q('writel 0x16001800 1')  # An unrelated receiver cannot start input 0.
    q('writel 0x16001938 0xff')
    q('writel 0x16001904 0x4001')
    q('writel 0x16001538 0x0f')
    q('writel 0x16001504 0x4001')
    check_vmi(q, qmp, False)
    # Restart SG with the receiver disconnected. Join after line 20 but
    # before line 60. Only line 60 can still arrive during this frame.
    q('writel 0x16000800 0')
    q('writel 0x16000800 1')
    q(f'clock_step {period}')
    middle = 2000 * 1000 // 96
    mark = 3000 * 1000 // 96
    q(f'clock_step {middle}')
    q('writel 0x16001538 0xff')
    q(f'clock_step {mark - middle - 1}')
    assert q('readl 0x16000100') == 0
    q('clock_step 1')
    assert q('readl 0x16000100') == 0x10
    q('writel 0x16000100 0x10')
    q('writel 0x16001504 0x8001')
    q(f'clock_step {period - mark}')
    q('writel 0x16001504 0x4001')
    q('writel 0x16001504 0x8001')  # Cancel the pending compares.
    q(f'clock_step {period}')
    assert q('readl 0x16000100') == 0
    q('writel 0x16000800 0')
    q('writel 0x16001504 0x4001')
    check_vmi(q, qmp, True)


def check_sg_edges(q):
    period = 5000 * 1000 // 96
    def status():
        return q('readl 0x16000164')

    def acknowledge(mask):
        assert status() == mask
        assert q('readl 0xd000214') & (1 << (181 % 32))
        q(f'writel 0x16000164 {mask:#x}')
        assert status() == 0
        assert not (q('readl 0xd000214') & (1 << (181 % 32)))

    for channel, polarity, width in ((0, 0, 25), (1, 1, 10)):
        base = 0x16000800 + 0x100 * channel
        for offset, value in ((0x0c, polarity << 16), (0x18, 99),
                              (0x28, 50), (0x1c, width), (0, 1)):
            q(f'writel {base + offset:#x} {value:#x}')
    q('writel 0x16000168 0x10000')
    q('writel 0x16000180 0x50000')  # Five-line SG1 IRQ delay.
    q('writel 0x16000170 1')
    q('writel 0x16000174 1')
    q('writel 0x16000160 0x101')
    q(f'clock_step {period}')
    acknowledge(1)
    five, fifteen, twenty_five = (50 * n * 1000 // 96 for n in (5, 15, 25))
    q(f'clock_step {five - 1}')
    assert status() == 0
    q('clock_step 1')
    acknowledge(0x100)
    # Re-arm the opposite edges during this frame, as V3.7 does in its ISR.
    q('writel 0x16000168 1')
    q('writel 0x16000170 1')
    q('writel 0x16000174 1')
    q(f'clock_step {fifteen - five - 1}')
    assert status() == 0
    q('clock_step 1')
    acknowledge(0x100)
    q(f'clock_step {twenty_five - fifteen}')
    acknowledge(1)

    q('writel 0x16000900 0')
    q('writel 0x16000858 0x100')  # Pulse width expressed in pixel clocks.
    q('writel 0x1600085c 13')
    q(f'clock_step {period - twenty_five}')
    assert status() == 0
    cycle_width = 13 * 1000 // 96
    q(f'clock_step {cycle_width - 1}')
    assert status() == 0
    q('clock_step 1')
    acknowledge(1)
    q(f'clock_step {period - cycle_width}')
    q('writel 0x16000160 0')
    q(f'clock_step {cycle_width}')
    assert status() == 0, 'masked SG edge was delivered'
    q('writel 0x16000160 1')
    q(f'clock_step {period - cycle_width}')
    q('writel 0x16000800 0')
    q(f'clock_step {period}')
    assert status() == 0, 'stopped SG generated an edge'


def check_independent_sg(q):
    period0 = 5000 * 1000 // 96
    period1 = 7500 * 1000 // 96
    restart_at = 6250 * 1000 // 96
    sg_flags = 0x16000164

    for base, lines, columns in ((0x16000800, 100, 50), (0x16000900, 125, 60)):
        q(f'writel {base + 0x18:#x} {lines - 1:#x}')
        q(f'writel {base + 0x1c:#x} 1')
        q(f'writel {base + 0x28:#x} {columns:#x}')
        q(f'writel {base:#x} 1')
    q('writel 0x16000160 0x101')

    q(f'clock_step {period0}')
    assert q(f'readl {sg_flags:#x}') == 1, 'SG1 ran on the SG0 period'
    q(f'writel {sg_flags:#x} 1')
    q(f'clock_step {restart_at - period0}')
    q('writel 0x16000800 0')
    q('writel 0x16000800 1')
    q(f'clock_step {period1 - restart_at - 1}')
    assert q(f'readl {sg_flags:#x}') == 0
    q('clock_step 1')
    assert q(f'readl {sg_flags:#x}') == 0x100, 'restarting SG0 shifted SG1'
    q(f'writel {sg_flags:#x} 0x100')
    q(f'clock_step {restart_at + period0 - period1 - 1}')
    assert q(f'readl {sg_flags:#x}') == 0
    q('clock_step 1')
    assert q(f'readl {sg_flags:#x}') == 1, 'SG0 skipped its restart deadline'


def check_ssg_counter(q, qmp):
    trigger, compare, clear = 0x0d156900, 0x0d156904, 0x0d156910
    enable, status = 0x0d156210, 0x0d156290
    pending, irq = 0x0d000214, 1 << (0xa6 % 32)
    delay = 2_000_000

    q(f'writel {compare:#x} 54000')
    q(f'writel {trigger:#x} 1')
    assert q(f'readl {trigger:#x}') == 3
    q(f'clock_step {delay - 1}')
    assert q(f'readl {status:#x}') == 0
    q('clock_step 1')
    assert q(f'readl {trigger:#x}') == 0
    assert q(f'readl {status:#x}') == 1 and not q(f'readl {pending:#x}') & irq
    q(f'writel {enable:#x} 1')
    assert q(f'readl {pending:#x}') & irq
    q(f'writel {status:#x} 1')
    assert q(f'readl {status:#x}') == 0 and not q(f'readl {pending:#x}') & irq

    q(f'writel {trigger:#x} 1')
    q(f'clock_step {delay // 2}')
    q(f'writel {clear:#x} 1')
    q(f'clock_step {delay - 1}')
    assert q(f'readl {status:#x}') == 0
    q('clock_step 1')
    assert q(f'readl {status:#x}') == 1

    q(f'writel {status:#x} 1')
    q(f'writel {trigger:#x} 1')
    q(f'writel {trigger:#x} 0')
    q(f'clock_step {delay}')
    assert q(f'readl {status:#x}') == 0
    q(f'writel {trigger:#x} 1')
    qmp('system_reset')
    q(f'clock_step {delay}')
    assert all(q(f'readl {reg:#x}') == 0 for reg in (enable, status, trigger, compare))


def check_still_dma(q, qmp, directory):
    pitch, height, width = 0xe00, 1344, 2008
    length = pitch * height
    y, c = 0x5ea705000, 0x5eab9d000
    low = 0x410000000
    irq = 1 << (206 % 32)

    for offset, value in ((0x40, 0x122), (0x44, 0x10011),
                          (0x48, height << 16 | width), (0x180, pitch << 16 | pitch),
                          (0x0c, 1)):
        write_reg(q, 0, offset, value)
    q(f'writeq {TDNR + 0x160:#x} {y:#x}')
    q(f'writeq {TDNR + 0x168:#x} {c:#x}')
    q(f'writeb {low:#x} {SENTINEL}')
    write_reg(q, 0, 4, 1)
    enable_vd(q)
    q(f'clock_step {PERIOD_NS * 2}')
    assert status(q, 0) == 0 and q(f'readb {y:#x}') == 0, 'DMA ran with SLVS stopped'

    q('writel 0x16001538 0xff')
    q('writel 0x16001504 0x4001')
    q(f'clock_step {PERIOD_NS}')
    data = (directory / '2008x1344-p3584.yc').read_bytes()
    for address, expected in ((y, data[:length]), (c, data[length:])):
        expect_memory(qmp, directory / 'dma.bin', address, expected)
    assert status(q, 0) == 1 and q('readl 0xd000218') & irq
    write_reg(q, 0, 0x10, 1)
    assert not (q('readl 0xd000218') & irq)

    # A bad second plane must leave both apertures untouched.
    write_reg(q, 0, 4, 0)
    q(f'writeb {y:#x} {SENTINEL}')
    q(f'writeq {TDNR + 0x168:#x} {c + 4:#x}')
    write_reg(q, 0, 4, 1)
    q(f'clock_step {PERIOD_NS * 2}')
    assert status(q, 0) == 0 and q(f'readb {y:#x}') == SENTINEL
    assert q(f'readb {low:#x}') == SENTINEL


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--qemu', type=Path, default=DEFAULT_QEMU)
    executable = parser.parse_args().qemu.resolve()
    env = {'S5M2_SENSOR_SYNC': '1', 'S5M2_ISP_EXPERIMENTAL': '1'}
    with tempfile.TemporaryDirectory(prefix='s5m2-tdnr-', dir='/tmp') as tmp:
        directory = Path(tmp)
        fixtures = {}
        rng = random.Random(0x3d)
        for shape in (LARGE, SMALL, COLD_START):
            width, height, pitch = shape
            # Opaque, distinct bytes exercise transport only, with no codec assumptions.
            planes = tuple(rng.randbytes(height * pitch) for _ in range(2))
            fixtures[shape] = planes
            (directory / f'{width}x{height}-p{pitch}.imcomp').write_bytes(b''.join(planes))
        dump = directory / 'dma.bin'
        replay = dict(env, S5M2_TDNR_FRAMES=tmp)
        with machine(executable, directory, replay) as (q, qmp):
            qmp('cont')
            check_sg_edges(q)
        with machine(executable, directory, replay) as (q, qmp):
            qmp('cont')
            check_independent_sg(q)
        with machine(executable, directory, env) as (q, qmp):
            qmp('cont')
            check_ssg_counter(q, qmp)
        with machine(executable, directory, env) as (q, qmp):
            qmp('cont')
            check_sensor_link(q, qmp)
        for settings, has_input in ((env, False), (replay, True)):
            with machine(executable, directory, settings) as (q, qmp):
                qmp('cont')
                check_vmi(q, qmp, has_input)
        with machine(executable, directory, replay) as (q, qmp):
            qmp('cont')  # Enable the virtual clock under the qtest accelerator.
            check_frames(q, qmp, dump, fixtures)
            check_rejected(q, qmp, dump)
        with machine(executable, directory, env) as (q, qmp):
            qmp('cont')
            enable_vd(q)
            check_missing_frame(q, LARGE)

        (directory / '3004x1688-p2304.imcomp').unlink()
        (directory / '1284x724-p1280.imcomp').unlink()
        with machine(executable, directory, replay) as (q, qmp):
            qmp('cont')
            enable_vd(q)
            check_missing_frame(q, LARGE)
            write_reg(q, 0, 4, 0)
            y, c = 0x405000000, 0x406000000
            configure(q, 0, SMALL, y, c)
            write_reg(q, 0, 4, 1)
            q(f'clock_step {PERIOD_NS}')
            assert status(q, 0) == 1
            for addr, plane in zip((y, c), fixtures[SMALL]):
                expect_memory(qmp, dump, addr, plane)
        required = 2 * SMALL[1] * SMALL[2]
        for size in (required - 1, required + 1):
            with (directory / '1284x860-p1280.imcomp').open('r+b') as frame:
                frame.truncate(size)
            try:
                with machine(executable, directory, replay):
                    raise AssertionError(f'accepted {size}-byte input')
            except RuntimeError as exc:
                message = str(exc)
                assert '1284x860-p1280.imcomp' in message and f'{required} bytes' in message, message
    with tempfile.TemporaryDirectory(prefix='s5m2-tdnr-still-', dir='/tmp') as tmp:
        directory = Path(tmp)
        length = 1344 * 0xe00
        (directory / '2008x1344-p3584.yc').write_bytes(b'Y' * length + b'C' * length)
        with machine(executable, directory, dict(env, S5M2_TDNR_FRAMES=tmp)) as (q, qmp):
            qmp('cont')
            check_still_dma(q, qmp, directory)
    print('PASS: SG clocks, SSG counter, VMI scan positions, four TDNR layouts, exact DMA, interrupts, reset and bounds')


if __name__ == '__main__':
    main()
