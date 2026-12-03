#!/usr/bin/env python3
"""Check V3.7 image pipeline registers, DMA and IEFW SRAM without firmware."""

import argparse
from pathlib import Path
import tempfile
import time

from s5m2_qtest import DEFAULT_QEMU, machine


def check(q, qmp):
    # Each pipe is readable. The third port broadcasts a command to both.
    def states(first):
        return tuple(q(f'readl {first + offset:#x}') for offset in (0, 0x1000))

    def expect(actual, expected, register):
        if actual != expected:
            raise AssertionError(f'{register:#x}: expected {expected}, got {actual}')

    triggers = [
        # First pipe register, start command, running status, stopped status.
        (0x16220800, 0x100, 0x100, 0x200),  # F_B2R bits 9:8
        (0x162C0004, 1, 3, 2),              # TDNR main
        (0x162C0804, 1, 1, 2),              # TDNR AutoKick
    ]
    for reg, start, active, idle in triggers:
        expect(states(reg), (idle, idle), reg)
        q(f'writel {reg:#x} {start:#x}')
        expect(states(reg), (active, idle), reg)
        q(f'writel {reg + 0x2000:#x} {start:#x}')
        expect(states(reg), (active, active), reg)
        q(f'writel {reg + 0x1000:#x} 0')
        expect(states(reg), (active, idle), reg)

    # V3.7 updates the mode fields with separate read/modify/write operations.
    # TDNRFRM preserves bit 8 and TDNRCTL preserves bits 0, 4 and 16.
    base = 0x162c0000
    q(f'writel {base + 0x40:#x} 0x100')
    mode = q(f'readl {base + 0x40:#x}')
    q(f'writel {base + 0x40:#x} {mode | 0x11:#x}')
    expect(states(base + 0x40), (0x111, 0), base + 0x40)
    q(f'writel {base + 0x44:#x} 0x10011')
    expect(states(base + 0x44), (0x10011, 0), base + 0x44)

    # The native str xN writes both halves, including address bits above 32.
    planes = (0x8aaba4100, 0x8ab30f100, 0)
    for i, address in enumerate(planes):
        reg = base + 0x160 + i * 8
        q(f'writeq {reg:#x} {address:#x}')
        expect(q(f'readq {reg:#x}'), address, reg)
        expect(q(f'readq {reg + 0x1000:#x}'), 0, reg + 0x1000)
    for reg, value in ((0x48, 0x06980bbc), (0x180, 0x12001200), (0x184, 0x100)):
        q(f'writel {base + 0x2000 + reg:#x} {value:#x}')
        expect(states(base + reg), (value, value), base + reg)
    q(f'writel {base + 0x0c:#x} 0x1111')
    q(f'writel {base + 0x10:#x} 0x1111')
    expect(states(base + 0x0c), (0x1111, 0), base + 0x0c)
    expect(states(base + 0x10), (0, 0), base + 0x10)

    zoom_ports = (0x17298090, 0x17298094, 0x17298098)
    for reg in zoom_ports:
        expect(q(f'readl {reg:#x}'), 0, reg)
        q(f'writel {reg:#x} 1')
        expect(q(f'readl {reg:#x}'), 1, reg)
    q('writel 0x17298094 0')
    expect(tuple(q(f'readl {reg:#x}') for reg in zoom_ports), (1, 0, 1), zoom_ports[0])

    # V3.7 configures an STU destination split across the transfer and
    # high-address registers, then programs the LDCHA grid parameters.
    stu_words = {
        0x17160098: 0x47000, 0x17160310: 0x3f000, 0x17160314: 0xc5c6780,
        0x17160804: 0x10030755, 0x17160810: 0x1800, 0x17160814: 0x3f0,
        0x17160914: 0x17780, 0x17160918: 0xfa80, 0x17160930: 0x307,
    }
    for reg, value in stu_words.items():
        q(f'writel {reg:#x} {value:#x}')
    for reg, value in stu_words.items():
        expect(q(f'readl {reg:#x}'), value, reg)

    qmp('system_reset')
    deadline = time.monotonic() + 5
    while states(0x162C0004) != (2, 2) and time.monotonic() < deadline:
        time.sleep(.02)
    for reg, _, _, idle in triggers:
        expect(states(reg), (idle, idle), reg)
    for reg in zoom_ports:
        expect(q(f'readl {reg:#x}'), 0, reg)
    for reg in stu_words:
        expect(q(f'readl {reg:#x}'), 0, reg)

    for offset in (0x0c, 0x40, 0x44, 0x48, 0x160, 0x164, 0x168, 0x16c, 0x180, 0x184):
        expect(states(base + offset), (0, 0), base + offset)

    # Writes outside the SRAM window must not alias its first or final word.
    words = {0x0E200400: 0x2468ACE0, 0x0E200404: 0x6642, 0x0E2007FC: 0xDDBBFFAA}
    for reg, value in words.items():
        q(f'writel {reg:#x} {value:#x}')
    for reg in (0x0E2003FC, 0x0E200800):
        q(f'writel {reg:#x} 0x12345678')
    for reg, value in words.items():
        expect(q(f'readl {reg:#x}'), value, reg)


def check_ldcha(q, grid):
    base, destination = 0x17160000, 0x404009000
    irq, pending = 1 << (380 % 32), 0xd000200 + (380 // 32) * 4

    def write(offset, value):
        q(f'writel {base + offset:#x} {value:#x}')

    def read(address, length):
        return q(f'read {address:#x} {length}').to_bytes(length, 'big')

    def start(width, height, mode, length, address=destination):
        write(0x800, 0)
        write(0x98, (address >> 28) << 12)
        write(0x314, address & 0xfffffff)
        write(0x310, length)
        write(0x914, width << 4)
        write(0x918, height << 4)
        write(0x804, mode)
        write(0x300, 1)
        assert q(f'readl {pending:#x}') & irq == 0
        write(0x800, 1)

    q(f'writel {destination - 4:#x} 0xa1b2c3d4')
    q(f'writel {destination + len(grid):#x} 0x56789abc')
    for width, height, mode, length, address in (
        (6008, 4008, 0x10030755, len(grid) - 8, destination),
        (1284, 860, 0x10091f33, 0x1ed80, destination),  # Truncated fixture.
        (6008, 4008, 0x10030755, len(grid), 0x423700000 - 64),
    ):
        start(width, height, mode, length, address)
        assert q(f'readl {pending:#x}') & irq == 0
        assert read(destination, 16) == bytes(16)

    start(6008, 4008, 0x10030755, len(grid))
    for offset in range(0, len(grid), 0x1000):
        assert read(destination + offset, 0x1000) == grid[offset:offset + 0x1000]
    assert q(f'readl {destination - 4:#x}') == 0xa1b2c3d4
    assert q(f'readl {destination + len(grid):#x}') == 0x56789abc
    assert q(f'readl {base + 0x300:#x}') & 1 == 0
    assert q(f'readl {base + 0x800:#x}') & 1 == 0
    assert q(f'readl {pending:#x}') & irq
    write(0x600, 1 << 10)
    assert q(f'readl {pending:#x}') & irq == 0


def check_ipu_versions(q):
    wrapper = 0x1e800000
    cores = [0x1e940000 + core * 0x40000 for core in range(4)]
    assert q(f'readl {wrapper + 0x0c:#x}') == 0x310
    q(f'writel {wrapper:#x} 0x3ffe00')
    assert q(f'readl {wrapper:#x}') == 0x3ffe00
    q(f'writel {wrapper + 0x24:#x} 1')
    assert q(f'readl {wrapper + 0x24:#x}') == 0
    assert q(f'readl {wrapper:#x}') == 0

    for index, core in enumerate(cores):
        q(f'writel {core + 0x20000:#x} 0xffffffff')
        assert q(f'readl {core + 0x20000:#x}') == 0x320
        q(f'writel {core + 0x2000:#x} {index + 1}')
    q(f'writel {cores[2] + 0x20004:#x} 1')
    assert q(f'readl {cores[2] + 0x20004:#x}') == 0
    assert [q(f'readl {core + 0x2000:#x}') for core in cores] == [1, 2, 0, 4]


def check_dce(q):
    wrapper = 0x1e800000
    pending, irq = 0xd000210, 1 << (149 % 32)
    idle = 0x7f80
    source, target = 0x404020000, 0x404030000
    source_pitch, target_pitch = 0x20, 0x30
    rows = [[5, 116, 230, 332, 402, 505, 610, 725],
            [821, 311, 125, 930, 510, 695, 410, 981]]

    def pack(samples):
        return b''.join(
            sum(v << (10 * i) for i, v in enumerate(samples[pos:pos + 3])).to_bytes(4, 'little')
            for pos in range(0, len(samples), 3)
        )

    def program(core, mode, dest):
        registers = {
            0: mode, 0x10: 0x84020000, 0x14: (2 << 16) | 8, 0x18: source_pitch,
            0x34: dest, 0x38: (2 << 16) | 12, 0x3c: target_pitch,
            0x20008: 5,
        }
        q(f'writel {core + 0x208:#x} 0')
        for off, value in registers.items():
            q(f'writel {core + off:#x} {value:#x}')
        q(f'writel {core + 0x208:#x} 1')

    for row, samples in enumerate(rows):
        data = (pack(samples) + b'\x5a' * source_pitch)[:source_pitch]
        q(f'write {source + source_pitch * row:#x} {len(data)} 0x{data.hex()}')
    assert q(f'readl {wrapper + 0x1c:#x}') == idle
    q('writel 0x1e9c020c 1')
    assert q(f'readl {wrapper + 0x1c:#x}') == idle & ~(1 << 12)
    q('writel 0x1e9e0004 1')
    assert q(f'readl {wrapper + 0x1c:#x}') == idle
    for core, mode, done in ((0x1e940000, 0x50080003, 1 << 9),
                             (0x1e980000, 0x50080033, 1 << 11)):
        chroma = mode == 0x50080033
        data = b'\xa5' * (2 * target_pitch)
        q(f'write {target:#x} {len(data)} 0x{data.hex()}')
        q(f'writel {wrapper:#x} 0')
        for invalid in (0x84020000, 0, 0x23800000):
            program(core, mode, invalid)
            assert q(f'readl {wrapper + 8:#x}') == 0
            assert q(f'readl {wrapper + 0x1c:#x}') == idle & ~(done >> 2)
            q(f'writel {core + 0x208:#x} 0')
            assert q(f'readl {wrapper + 0x1c:#x}') == idle
        program(core, mode, 0x04030000)
        assert q(f'readl {wrapper + 8:#x}') == done
        assert q(f'readl {wrapper + 0x1c:#x}') == idle
        assert q(f'readl {pending:#x}') & irq == 0
        q(f'writel {wrapper + 8:#x} 0')
        assert q(f'readl {wrapper + 8:#x}') == done
        q(f'writel {wrapper:#x} {done:#x}')
        assert q(f'readl {pending:#x}') & irq
        for row, samples in enumerate(rows):
            src = samples[-2:] * 2 if chroma else samples[-1:] * 4
            expected = pack(samples + src).ljust(target_pitch, b'\xa5')
            got = q(f'read {target + row * target_pitch:#x} {target_pitch}')
            assert got.to_bytes(target_pitch, 'big') == expected
        q(f'writel {wrapper + 4:#x} {done:#x}')
        assert q(f'readl {wrapper + 8:#x}') == 0
        assert q(f'readl {pending:#x}') & irq == 0


def check_sensor_receiver(q, qmp):
    control = 0x16000408
    q(f'writeq {control:#x} 0x1000000010000000')
    assert q(f'readl {control + 4:#x}') == 0x10000000
    q(f'writel {control:#x} {q(f"readl {control:#x}") | 0x11000:#x}')
    assert q(f'readq {control:#x}') == 0x1000000010011000

    for receiver in range(4):
        base = 0x16001400 + receiver * 0x400
        q(f'writel {base + 0x104:#x} 0x8000')
        stopped = q(f'readl {base + 0x104:#x}')
        q(f'writel {base + 0x104:#x} {stopped | 1:#x}')
        assert q(f'readl {base + 0x104:#x}') == 0x8001
        q(f'writel {base + 0x138:#x} {0xff >> receiver:#x}')
        q(f'writel {base + 0x204:#x} 0x4001')
        assert q(f'readl {base + 0x104:#x}') == 0x8001
        assert q(f'readl {base + 0x204:#x}') == 0x4001
        for off in (0x24, 0x108, 0x110, 0x118, 0x11c, 0x208):
            q(f'writel {base + off:#x} 0xffffffff')
            assert q(f'readl {base + off:#x}') == 0
    for receiver in range(4):
        assert q(f'readl {0x16001538 + receiver * 0x400:#x}') == 0xff >> receiver

    for hole in (0x16000458, 0x16000520, 0x1600065c, 0x1600142c, 0x16001700):
        q(f'writel {hole:#x} 0xffffffff')
        assert q(f'readl {hole:#x}') == 0
    qmp('system_reset')
    deadline = time.monotonic() + 5
    while q(f'readq {control:#x}') and time.monotonic() < deadline:
        time.sleep(.02)
    assert q(f'readq {control:#x}') == 0
    for receiver in range(4):
        for off in (0x104, 0x138, 0x204):
            assert q(f'readl {0x16001400 + receiver * 0x400 + off:#x}') == 0


def check_sensor_flags(q, qmp):
    status = (0x16000100, 0x16000104, 0x16000164, 0x160001a0)
    # Firmware acknowledges these four sets of interrupt flags by writing ones.
    for reg in status:
        q(f'writel {reg:#x} 0xffffffff')
        assert q(f'readl {reg:#x}') == 0, f'W1C created status at {reg:#x}'

    qmp('cont')
    q('writel 0x16000160 0x101')
    q('writel 0x16000800 1')
    q('writel 0x16000900 1')
    q(f'clock_step {1_000_000_000 // 60}')
    sg = 0x16000164
    irq = 1 << (181 % 32)
    assert q(f'readl {sg:#x}') == 0x101
    assert q('readl 0xd000214') & irq
    q(f'writel {sg:#x} 0x1')
    assert q(f'readl {sg:#x}') == 0x100
    assert q('readl 0xd000214') & irq
    q(f'writel {sg:#x} 0x100')
    assert q('readl 0xd000214') & irq == 0
    assert all(q(f'readl {reg:#x}') == 0 for reg in status)


def check_r2y(q, qmp):
    # F_R2Y start/stop is separate from the three triggers in the DMA bank.
    first, second = 0x16300000, 0x16380000
    assert q(f'readl {second:#x}') == 0x200
    q(f'writel {second:#x} 0x80100')
    assert q(f'readl {second:#x}') == 0x80100
    assert q(f'readl {first:#x}') == 0x200
    q(f'writel {second:#x} 0x80000')
    assert q(f'readl {second:#x}') == 0x80200
    regs = [base + off for base in (0x16308000, 0x16388000)
            for off in (0x004, 0x1100, 0x1200)]
    for reg in regs:
        assert q(f'readl {reg:#x}') == 2
        q(f'writel {reg:#x} 1')
        assert q(f'readl {reg:#x}') == 1
    for reg in regs[:3]:
        q(f'writel {reg:#x} 0')
    assert tuple(q(f'readl {reg:#x}') for reg in regs) == (2, 2, 2, 1, 1, 1)
    for offset, value in ((0x8, 0x12), (0x114, 0x10), (0x33a0, 0x2000200),
                          (0x9040, 0x330731), (0x9318, 1)):
        q(f'writel {second + offset:#x} {value:#x}')
        assert q(f'readl {second + offset:#x}') == value
        assert q(f'readl {first + offset:#x}') == 0
    for offset, address in ((0x9120, 0x5f95c4000), (0x9128, 0x5fc6b1000),
                            (0x9210, 0x462201280), (0x9218, 0x464346280)):
        q(f'writeq {second + offset:#x} {address:#x}')
        assert q(f'readq {second + offset:#x}') == address
        assert q(f'readq {first + offset:#x}') == 0
    for offset in (0xc, 0x8014, 0x9044, 0x9314):
        q(f'writel {second + offset:#x} 0xffffffff')
        assert q(f'readl {second + offset:#x}') == 0
    q(f'writel {second + 0x8004:#x} 0x11')
    assert q(f'readl {second + 0x8004:#x}') == 0x11
    q(f'writel {second + 0x8004:#x} 0x10')
    assert q(f'readl {second + 0x8004:#x}') == 0x12
    q(f'writel {second + 0x8004:#x} 0x11')
    qmp('system_reset')
    deadline = time.monotonic() + 5
    while q(f'readl {regs[-1]:#x}') != 2 and time.monotonic() < deadline:
        time.sleep(.02)
    assert all(q(f'readl {reg:#x}') == 2 for reg in regs)
    assert q(f'readq {second + 0x9120:#x}') == 0
    assert q(f'readl {second + 0x9040:#x}') == 0
    assert q(f'readl {second:#x}') == 0x200


def check_sro(q, qmp):
    first, second, broadcast = 0x16100000, 0x16108000, 0x16110000
    control, pwch0, pwch1 = 0x10, 0x3e00, 0x3f00
    address, enable, flags = 0x40, 0x1c, 0x20
    pg, akick = 0x100, 0x7804
    pg_regs = (0x11, 0x7dc, 0xc3c, 0xd, 0x32, 0)

    q(f'writeq {second + control:#x} 0x100100010')
    assert q(f'readq {second + control:#x}') == 0x100100010
    assert q(f'readq {first + control:#x}') == 0
    q(f'writel {second + control:#x} 0x100011')
    assert q(f'readq {second + control:#x}') == 0x100100011

    for index, value in enumerate(pg_regs, start=1):
        q(f'writel {second + pg + 4 * index:#x} {value:#x}')
    for index, value in enumerate(pg_regs, start=1):
        assert q(f'readl {second + pg + 4 * index:#x}') == value
        assert q(f'readl {first + pg + 4 * index:#x}') == 0
    for command, expected in ((1, 1), (0, 2), (1, 1), (2, 2)):
        q(f'writel {broadcast + pg:#x} {command}')
        for base in (first, second):
            assert q(f'readl {base + pg:#x}') == expected
    q(f'writel {second + pg:#x} 1')
    assert q(f'readl {first + pg:#x}') == 2
    assert q(f'readl {second + pg:#x}') == 1

    q(f'writel {second + akick:#x} 0x11')
    assert q(f'readl {first + akick:#x}') == 2
    assert q(f'readl {second + akick:#x}') == 0x11
    q(f'writel {second + akick:#x} 0x10')
    assert q(f'readl {second + akick:#x}') == 0x12
    q(f'writel {broadcast + akick:#x} 1')
    for base in (first, second):
        assert q(f'readl {base + akick:#x}') == 1
    q(f'writeq {second + 0x7900:#x} 0x1020304050607080')
    assert q(f'readq {second + 0x7900:#x}') == 0x1020304050607080
    assert q(f'readq {first + 0x7900:#x}') == 0

    q(f'writeq {second + pwch0 + address:#x} 0x48e834c80')
    q(f'writeq {second + pwch1 + address:#x} 0x48e837e80')
    assert q(f'readq {second + pwch0 + address:#x}') == 0x48e834c80
    assert q(f'readq {second + pwch1 + address:#x}') == 0x48e837e80
    assert q(f'readq {first + pwch0 + address:#x}') == 0

    q(f'writel {broadcast + pwch0 + enable:#x} 0x111')
    q(f'writel {second + pwch0 + flags:#x} 0x111')
    for base in (first, second):
        assert q(f'readl {base + pwch0 + enable:#x}') == 0x111
        assert q(f'readl {base + pwch1 + enable:#x}') == 0
        assert q(f'readl {base + pwch0 + flags:#x}') == 0

    qmp('system_reset')
    deadline = time.monotonic() + 5
    while q(f'readq {second + control:#x}') and time.monotonic() < deadline:
        time.sleep(.02)
    for base in (first, second):
        assert q(f'readq {base + control:#x}') == 0
        assert q(f'readl {base + pg:#x}') == 2
        assert q(f'readl {base + pg + 4:#x}') == 0
        assert q(f'readl {base + akick:#x}') == 2
        assert q(f'readq {base + 0x7900:#x}') == 0
        assert q(f'readq {base + pwch0 + address:#x}') == 0
        assert q(f'readl {base + pwch0 + enable:#x}') == 0


def check_ltm(q, qmp):
    first, second, broadcast = 0x16240000, 0x16242000, 0x16244000
    for base in (first, second):
        assert q(f'readl {base + 0x808:#x}') == 2

    q(f'writeq {second + 0x870:#x} 0x5f95c4000')
    q(f'writeq {second + 0x878:#x} 0x5fc6b1000')
    q(f'writel {second + 0x8c0:#x} 0x3200')
    q(f'writel {second + 0x818:#x} 0x12320001')
    q(f'writel {second + 0x81c:#x} 0xffffffff')
    assert q(f'readq {first + 0x870:#x}') == 0
    assert q(f'readq {second + 0x870:#x}') == 0x5f95c4000
    assert q(f'readq {second + 0x878:#x}') == 0x5fc6b1000
    assert q(f'readl {second + 0x8c0:#x}') == 0x3200
    assert q(f'readl {second + 0x818:#x}') == 0x12320001
    assert q(f'readl {second + 0x81c:#x}') == 0
    q(f'writel {broadcast + 0x838:#x} 0x31b')
    for base in (first, second):
        assert q(f'readl {base + 0x838:#x}') == 0x31b

    qmp('system_reset')
    deadline = time.monotonic() + 5
    while q(f'readq {second + 0x870:#x}') and time.monotonic() < deadline:
        time.sleep(.02)
    for base in (first, second):
        assert q(f'readq {base + 0x870:#x}') == 0
        assert q(f'readl {base + 0x818:#x}') == 0
        assert q(f'readl {base + 0x838:#x}') == 0
        assert q(f'readl {base + 0x808:#x}') == 2


def configure_sro_reader(q, source, channel, lines, *, read_x=0, read_width=0xc3c):
    bus = source * 2
    reader = 0x16651000 + channel * 0x400
    desc = reader + 0x200
    prch = 0x1610c800 + channel * 0x100
    m2p = 0x1610c000 + channel * 0x100
    pitch, packed_pitch = 0x6400, 0x3e00

    q(f'writeq {desc + 0x10:#x} {bus:#x}')
    q(f'writeq {desc + 0x20:#x} {source:#x}')
    for offset, value in ((0, 0x2004), (0x18, pitch * lines), (0x1c, pitch),
                          (0x28, packed_pitch * lines), (0x2c, packed_pitch),
                          (0x44, lines << 16 | read_width),
                          (0x4c, channel * 0x17c0 + read_x)):
        q(f'writel {desc + offset:#x} {value:#x}')
    q(f'writel {reader + 8:#x} {0x2100 | channel:#x}')
    q(f'writel {reader + 12:#x} 1')
    q(f'writel {reader:#x} 1')

    q(f'writeq {prch + 0x40:#x} {bus + channel * pitch // 2 + 2 * read_x:#x}')
    q(f'writel {prch + 0x0c:#x} 0x203')
    q(f'writel {prch + 0x80:#x} {pitch:#x}')
    q(f'writel {prch + 0x84:#x} {lines}')
    q(f'writel {prch + 0x88:#x} {read_width * 2:#x}')
    return prch, m2p, desc


def check_sro_prch(q, qmp):
    source = 0x403800000
    pending = 0xd000214
    irq1 = 1 << (190 % 32)
    irq0 = 1 << (187 % 32)
    prch, m2p, desc = configure_sro_reader(q, source, 1, 4)

    q(f'writel {source:#x} 0x779a1053')
    q(f'writel {prch:#x} 1')
    assert q(f'readl {prch + 0x14:#x}') == 0
    q(f'writel {m2p:#x} 1')
    assert q(f'readl {prch + 0x14:#x}') == 1
    assert q(f'readl {source:#x}') == 0x779a1053
    assert q(f'readl {pending:#x}') & (irq0 | irq1) == 0

    q(f'writel {prch + 0x10:#x} 1')
    assert q(f'readl {pending:#x}') & (irq0 | irq1) == irq1
    q(f'writel {prch + 0x14:#x} 0x10')
    assert q(f'readl {prch + 0x14:#x}') == 1
    q(f'writel {prch + 0x14:#x} 1')
    assert q(f'readl {pending:#x}') & (irq0 | irq1) == 0
    q(f'writel {prch:#x} 1')
    assert q(f'readl {prch + 0x14:#x}') == 0

    q(f'writel {prch:#x} 2')
    q(f'writeq {desc + 0x20:#x} {0x423700000 - 0x3e00:#x}')
    q(f'writel {prch:#x} 1')
    assert q(f'readl {prch + 0x14:#x}') == 0
    assert q(f'readl {pending:#x}') & (irq0 | irq1) == 0
    q(f'writel {prch:#x} 2')
    q(f'writeq {desc + 0x20:#x} {source:#x}')
    q(f'writel {prch:#x} 1')
    assert q(f'readl {prch + 0x14:#x}') == 1

    qmp('system_reset')
    deadline = time.monotonic() + 5
    while q(f'readl {prch:#x}') != 2 and time.monotonic() < deadline:
        time.sleep(.02)
    assert q(f'readl {prch:#x}') == 2
    assert q(f'readl {prch + 0x14:#x}') == 0
    assert q(f'readl {pending:#x}') & (irq0 | irq1) == 0


def check_sro_pwch(executable, directory):
    source, dest = 0x403800000, 0x407000000
    pitch, row_bytes, lines = 0x6400, 0xbf8 * 4, 0x7d4
    ltm = 0x16242000
    ltm_plane = 0x3200 * 4008
    ltm_output = 0x5f95c4000
    ltm_irq = 1 << (174 % 32)
    source_file = directory / 'sro-test-source'
    pixels = directory / 'sro-test-pixels'
    window2 = directory / 'sro-test-window2'
    yc = directory / 'ltm-test-yc'
    dump = directory / 'sro-test-ddr'
    with source_file.open('wb') as frame:
        frame.write(b'\x55')
        frame.truncate(0x3e00 * 2012)
    rows = tuple((row.to_bytes(2, 'little') * (row_bytes // 2),
                  (row ^ 0x6400).to_bytes(2, 'little') * (row_bytes // 2))
                 for row in range(lines))
    with pixels.open('wb') as frame:
        for left, right in rows:
            frame.write(left)
            frame.write(right)
    window2_width = 0xb80
    window2_row_bytes = window2_width * 4
    window2_rows = tuple((bytes([row % 251]) * window2_row_bytes,
                          bytes([253 - row % 251]) * window2_row_bytes)
                         for row in range(lines))
    with window2.open('wb') as frame:
        for left, right in window2_rows:
            frame.write(left)
            frame.write(right)
    with yc.open('wb') as frame:
        for plane, markers in enumerate((b'Yy', b'Cc')):
            for row in (0, 4007):
                for offset, marker in ((0, markers[:1]), (0x17ff, markers[1:]),
                                       (0x1800, b'T'), (0x2eef, b't'), (0x2ef0, b'P')):
                    frame.seek(plane * ltm_plane + row * 0x3200 + offset)
                    frame.write(marker)
        frame.truncate(2 * ltm_plane)
    env = {'S5M2_SEN_RAW_FRAME': str(source_file), 'S5M2_SRO_RAW_OUTPUT': str(pixels),
           'S5M2_SRO_RAW_OUTPUT_WINDOW2': str(window2), 'S5M2_LTM_YC_FRAME': str(yc)}
    with machine(executable, directory, env) as (q, qmp):
        qmp('cont')
        prch = []
        pwch = []
        for channel in (0, 1):
            reader, m2p, _ = configure_sro_reader(q, source, channel, 2012)
            prch.append(reader)
            p2m = 0x1610bc00 + 0x100 * channel
            writer = 0x1610be00 + 0x100 * channel
            pwch.append(writer)
            for offset, value in ((4, 1), (8, 0x300), (0xc, 0x800),
                                  (0x14, 0xffff), (0x18, 0xce), (0x50, 4),
                                  (0x54, 8), (0x58, lines), (0x5c, 0xbf8), (0, 1)):
                q(f'writel {p2m + offset:#x} {value:#x}')
            q(f'writeq {writer + 0x40:#x} {dest + channel * pitch // 2:#x}')
            for offset, value in ((4, 1), (0xc, 0x203), (0x80, pitch), (0, 1)):
                q(f'writel {writer + offset:#x} {value:#x}')
            q(f'writel {m2p:#x} 1')

        def transfers():
            return tuple(q(f'readl {p + 0x20:#x}') for p in pwch)

        for address in (dest - 1, dest, dest + row_bytes, dest + pitch * lines):
            q(f'writeb {address:#x} 0x91')
        for reader in prch:
            q(f'writel {reader:#x} 1')
        assert transfers() == (0, 0)
        assert q(f'readb {dest:#x}') == 0x91
        # Restart with the matched encoded input to enable both writes.
        for reader in prch:
            q(f'writel {reader:#x} 2')
        q(f'writeb {source:#x} 0x55')
        q(f'writel {prch[0]:#x} 1')
        assert transfers() == (0, 0)
        q(f'writel {prch[1]:#x} 1')
        assert transfers() == (1, 1)
        irq = 1 << (190 % 32)
        assert not q('readl 0xd000214') & irq
        for writer in pwch:
            q(f'writel {writer + 0x1c:#x} 1')
        assert q('readl 0xd000214') & irq
        q(f'writel {pwch[0] + 0x20:#x} 1')
        assert transfers() == (0, 1)
        assert q('readl 0xd000214') & irq
        q(f'writel {pwch[1] + 0x20:#x} 1')
        assert not q('readl 0xd000214') & irq
        qmp('pmemsave', val=dest, size=pitch * lines, filename=str(dump))
        data = dump.read_bytes()
        for row, (left, right) in enumerate(rows):
            start = row * pitch
            right_start = start + pitch // 2
            assert data[start:start + row_bytes] == left
            assert data[right_start:right_start + row_bytes] == right
        for address in (dest - 1, dest + row_bytes, dest + pitch * lines):
            assert q(f'readb {address:#x}') == 0x91

        akick, akick_enable, akick_flags = 0x1610f804, 0x1610f810, 0x1610f814
        for reader in prch:
            q(f'writel {reader:#x} 2')
        q('writel 0x1610fc04 2012')
        q(f'writeb {dest:#x} 0x91')
        for reader in prch:
            q(f'writel {reader:#x} 1')
        assert transfers() == (0, 0)
        assert q(f'readl {akick_flags:#x}') == 0
        assert q(f'readb {dest:#x}') == 0x91
        q(f'writel {akick:#x} 1')
        assert transfers() == (1, 1)
        assert q(f'readb {dest:#x}') == 0
        assert q(f'readl {akick_flags:#x}') == 0x21
        for writer in pwch:
            q(f'writel {writer + 0x20:#x} 1')
        assert not q('readl 0xd000214') & irq
        q(f'writel {akick_enable:#x} 0x21')
        assert q('readl 0xd000214') & irq
        q(f'writel {akick_flags:#x} 1')
        assert q(f'readl {akick_flags:#x}') == 0x20
        assert q('readl 0xd000214') & irq
        q(f'writel {akick_enable:#x} 0')
        assert not q('readl 0xd000214') & irq
        q(f'writel {akick_enable:#x} 0x20')
        assert q('readl 0xd000214') & irq
        q(f'writel {akick_flags:#x} 0x20')
        assert not q('readl 0xd000214') & irq

        vdf_enable, vdf_flags = 0x1610802c, 0x16108030
        vdf_irq = 1 << (191 % 32)
        assert q(f'readl {vdf_flags:#x}') == 1
        assert not q('readl 0xd000214') & vdf_irq
        q(f'writel {vdf_enable:#x} 1')
        assert q('readl 0xd000214') & vdf_irq
        assert not q('readl 0xd000214') & irq
        q(f'writel {vdf_flags:#x} 0x10')
        assert q('readl 0xd000214') & vdf_irq
        q(f'writel {vdf_flags:#x} 1')
        assert not q('readl 0xd000214') & vdf_irq

        for reader in prch:
            q(f'writel {reader:#x} 2')
        end = 0x423700000
        bad_dest = end - (lines - 1) * pitch - pitch // 2
        q(f'writeq {pwch[0] + 0x40:#x} {bad_dest:#x}')
        q(f'writeq {pwch[1] + 0x40:#x} {bad_dest + pitch // 2:#x}')
        q(f'writeb {bad_dest:#x} 0x91')
        for reader in prch:
            q(f'writel {reader:#x} 1')
        assert transfers() == (0, 0)
        assert q(f'readb {bad_dest:#x}') == 0x91

        q(f'writel {akick:#x} 2')
        window2_dest = dest + 0x4000000
        for channel, reader in enumerate(prch):
            q(f'writel {reader:#x} 2')
            configure_sro_reader(q, source, channel, 2012, read_x=0xbc4, read_width=0xbc4)
            p2m = 0x1610bc00 + channel * 0x100
            q(f'writel {p2m + 0x54:#x} 0x3c')
            q(f'writel {p2m + 0x5c:#x} {window2_width:#x}')
            writer = pwch[channel]
            q(f'writeq {writer + 0x40:#x} {window2_dest + channel * pitch // 2:#x}')
            q(f'writel {reader:#x} 1')
        assert transfers() == (0, 0)
        q(f'writel {akick:#x} 1')
        assert transfers() == (1, 1)
        qmp('pmemsave', val=window2_dest, size=pitch * lines, filename=str(dump))
        data = dump.read_bytes()
        for row, (left, right) in enumerate(window2_rows):
            start = row * pitch
            right_start = start + pitch // 2
            assert data[start:start + window2_row_bytes] == left
            assert data[right_start:right_start + window2_row_bytes] == right

        for reader in prch:
            q(f'writel {reader:#x} 2')
        for writer in pwch:
            q(f'writel {writer + 0x20:#x} 1')
        q(f'writel {akick:#x} 2')
        q(f'writel {akick_flags:#x} 0xffffffff')
        q(f'writel {vdf_flags:#x} 1')
        q(f'writel {vdf_enable:#x} 1')
        q(f'writel {akick_enable:#x} 0x21')
        q(f'writel 0x1610fc04 {lines}')
        q(f'writel {akick:#x} 1')
        for offset, address in ((0x860, dest), (0x868, dest),
                                (0x870, ltm_output), (0x878, ltm_output + ltm_plane)):
            q(f'writeq {ltm + offset:#x} {address:#x}')
        for offset, value in ((0x880, 0xc00), (0x888, 4008),
                              (0x8c0, 0x3200), (0x8c8, 0x3200), (0x808, 1)):
            q(f'writel {ltm + offset:#x} {value:#x}')
        assert q(f'readl {ltm + 0x81c:#x}') == 0
        for channel, reader in enumerate(prch):
            output_address = dest + channel * pitch // 2
            q(f'writel {reader:#x} 2')
            q(f'writel {reader + 0x14:#x} 1')
            q(f'writeq {reader + 0x40:#x} {output_address + row_bytes:#x}')
            q(f'writel {reader + 0x84:#x} {lines}')
            q(f'writel {reader + 0x88:#x} 0x18dc')
            q(f'writel {reader:#x} 1')
            assert q(f'readl {reader + 0x14:#x}') == 0
            q(f'writel {reader:#x} 2')
            q(f'writeq {reader + 0x40:#x} {output_address:#x}')
            q(f'writel {reader:#x} 1')
            assert q(f'readl {reader + 0x14:#x}') == 1
            if channel == 0:
                assert q(f'readl {ltm + 0x81c:#x}') == 0
                assert q(f'readb {ltm_output:#x}') == 0
                assert q(f'readl {vdf_flags:#x}') == 0
                assert q(f'readl {akick_flags:#x}') == 0

        assert q(f'readl {vdf_flags:#x}') == 1
        assert q(f'readl {akick_flags:#x}') == 0x21
        assert q('readl 0xd000214') & (irq | vdf_irq) == (irq | vdf_irq)
        q(f'writel {vdf_flags:#x} 1')
        q(f'writel {akick_flags:#x} 0x21')
        assert not q('readl 0xd000214') & (irq | vdf_irq)
        q(f'writel {akick:#x} 1')
        assert q(f'readl {vdf_flags:#x}') == 0
        q(f'writel {akick:#x} 2')
        q(f'writel 0x1610fc04 {lines - 1}')
        q(f'writel {akick:#x} 1')
        assert q(f'readl {vdf_flags:#x}') == 0
        q(f'writel {akick:#x} 2')
        q(f'writel 0x1610fc04 {lines}')
        q(f'writel {akick:#x} 1')
        assert q(f'readl {vdf_flags:#x}') == 1
        assert q(f'readl {ltm + 0x81c:#x}') == 1
        assert q(f'readl {ltm - 0x2000 + 0x81c:#x}') == 0
        assert not q('readl 0xd000214') & ltm_irq
        q(f'writel {ltm + 0x818:#x} 1')
        assert q('readl 0xd000214') & ltm_irq
        q(f'writel {ltm + 0x81c:#x} 2')
        assert q('readl 0xd000214') & ltm_irq
        q(f'writel {ltm + 0x81c:#x} 1')
        assert not q('readl 0xd000214') & ltm_irq
        q(f'writel {ltm + 0x808:#x} 1')
        assert q(f'readl {ltm + 0x81c:#x}') == 0
        def check_ltm_rows(active):
            qmp('pmemsave', val=ltm_output, size=2 * ltm_plane, filename=str(dump))
            padding = bytes(0x3200 - active)
            with yc.open('rb') as fixture, dump.open('rb') as actual:
                for _ in range(2 * 4008):
                    row = fixture.read(0x3200)
                    assert actual.read(0x3200) == row[:active] + padding
                assert actual.read(1) == b''

        check_ltm_rows(0x1800)

        q(f'writel {ltm + 0x808:#x} 2')
        q(f'writeq {ltm + 0x878:#x} {ltm_output + ltm_plane + 4:#x}')
        q(f'writel {ltm + 0x808:#x} 1')
        assert q(f'readl {ltm + 0x81c:#x}') == 0
        q(f'writel {ltm + 0x808:#x} 2')
        q(f'writeq {ltm + 0x878:#x} {ltm_output + ltm_plane:#x}')
        q(f'writel {ltm + 0x808:#x} 1')
        assert q('readl 0xd000214') & ltm_irq
        q(f'writel {ltm + 0x81c:#x} 1')
        for channel, reader in enumerate(prch):
            q(f'writel {reader + 0x14:#x} 1')
            q(f'writeq {reader + 0x40:#x} {dest + channel * pitch // 2 + 0x1724:#x}')
            q(f'writel {reader + 0x88:#x} 0x17cc')
        for offset, address in ((0x860, dest + 0x2fe), (0x868, dest + 0x2fe),
                                (0x870, ltm_output + 0x1800),
                                (0x878, ltm_output + ltm_plane + 0x1800)):
            q(f'writeq {ltm + offset:#x} {address:#x}')
        q(f'writel {ltm + 0x880:#x} 0xb78')
        q(f'writel {ltm + 0x808:#x} 1')
        for reader in prch:
            assert not q('readl 0xd000214') & ltm_irq
            q(f'writel {reader:#x} 1')
            assert q(f'readl {reader + 0x14:#x}') == 1
        assert q('readl 0xd000214') & ltm_irq
        check_ltm_rows(0x2ef0)

        r2y, y = 0x16380000, 0x411000000
        out_pitch = 0x2200
        c = y + out_pitch * 4008
        r2y_irq = 1 << (178 % 32)

        def program_r2y(x, width, chroma):
            dest_x = x // 3 * 4
            for offset, address in ((0x9120, ltm_output + x * 2),
                                    (0x9128, ltm_output + ltm_plane + x * 2),
                                    (0x9210, y + dest_x), (0x9218, chroma + dest_x)):
                q(f'writeq {r2y + offset:#x} {address:#x}')
            for offset, value in ((0x9104, 0x1303), (0x9140, 0x3200), (0x9144, 0x3200),
                                  (0x9150, width + 6), (0x9154, 4008), (0x9204, 0x400078),
                                  (0x9220, out_pitch), (0x9234, width << 16), (0x9238, 4008 << 16)):
                q(f'writel {r2y + offset:#x} {value:#x}')
            q(f'writel {r2y + 0x9200:#x} 1')
            q(f'writel {r2y:#x} 0x100')
            assert q(f'readl {r2y + 0x9044:#x}') == 0
            q(f'writel {r2y + 0x9100:#x} 1')

        guards = (y - 1, y + 8012, y + out_pitch - 1, c + out_pitch * 4008)
        for address in (*guards, y):
            q(f'writeb {address:#x} 0xe3')
        program_r2y(0, 0xc00, y)
        assert q(f'readb {y:#x}') == 0xe3
        assert q(f'readl {r2y + 0x9044:#x}') == 0
        q(f'writel {r2y + 0x9100:#x} 2')
        program_r2y(0, 0xc00, c)
        assert q(f'readl {r2y + 0x9044:#x}') == 0x20
        assert q(f'readl {r2y + 0x9200:#x}') == 2
        assert not q('readl 0xd000214') & r2y_irq
        q(f'writel {r2y + 0x9040:#x} 0x20')
        assert q('readl 0xd000214') & r2y_irq
        q(f'writel {r2y + 0x9044:#x} 0x20')
        assert not q('readl 0xd000214') & r2y_irq
        program_r2y(0xc00, 0xb78, c)
        assert q('readl 0xd000214') & r2y_irq
        for base, first_sample in ((y, 22), (c, 16)):
            for row in (0, 4007):
                start = base + row * out_pitch
                assert q(f'readl {start:#x}') == first_sample
                assert q(f'readl {start + 0x1000:#x}') == 21
                assert q(f'readl {start + 8008:#x}') == 0x3ff << 10
        for address in guards:
            assert q(f'readb {address:#x}') == 0xe3

        cnr, filtered_y = 0x16401000, 0x418000000
        filtered_c = filtered_y + out_pitch * 4008
        cnr_irq = 1 << (172 % 32)

        def program_cnr(bank, first, mode, dst_y, dst_c):
            for offset, address in ((0xa0, y + first * out_pitch),
                                    (0xb0, c + first * out_pitch),
                                    (0xc8, dst_y), (0xd8, dst_c)):
                q(f'writeq {bank + offset:#x} {address:#x}')
            for offset, value in ((0x4, 1), (0x14, mode),
                                  (0x80, 0x42), (0x84, 6016), (0x88, 64),
                                  (0xa8, out_pitch), (0xc0, out_pitch),
                                  (0xd0, out_pitch), (0xe8, out_pitch), (0x8, 1)):
                q(f'writel {bank + offset:#x} {value:#x}')

        q(f'writeb {filtered_y + 32 * out_pitch:#x} 0xef')
        q(f'writeb {filtered_y + 8012:#x} 0xe4')
        program_cnr(cnr, 0, 0x10, filtered_y, c)
        assert q(f'readl {cnr + 0x10:#x}') == 0
        program_cnr(cnr, 0, 0x10, filtered_y, filtered_c)
        assert q(f'readl {cnr + 0x10:#x}') == 1
        assert q(f'readl {cnr + 0x8:#x}') == 0
        assert not q('readl 0xd000214') & cnr_irq
        q(f'writel {cnr + 0xc:#x} 1')
        assert q('readl 0xd000214') & cnr_irq
        tail = cnr + 0x1000
        offset = (4008 - 32) * out_pitch
        q(f'writel {tail + 0xc:#x} 1')
        program_cnr(tail, 4008 - 64, (4008 - 56) << 16 | 1,
                    filtered_y + offset, filtered_c + offset)
        q(f'writel {cnr + 0x10:#x} 1')
        assert q('readl 0xd000214') & cnr_irq
        q(f'writel {tail + 0x10:#x} 1')
        assert not q('readl 0xd000214') & cnr_irq
        for src, dst in ((y, filtered_y), (c, filtered_c)):
            for row in (0, 4007):
                for offset in (0, 0x1000, 8008):
                    start = row * out_pitch + offset
                    assert q(f'readl {dst + start:#x}') == q(f'readl {src + start:#x}')
        assert q(f'readb {filtered_y + 8012:#x}') == 0xe4
        assert q(f'readb {filtered_y + 32 * out_pitch:#x}') == 0xef
        qmp('system_reset')
        deadline = time.monotonic() + 5
        while q(f'readl {ltm + 0x81c:#x}') and time.monotonic() < deadline:
            time.sleep(.02)
        assert q(f'readl {ltm + 0x81c:#x}') == 0
        assert not q('readl 0xd000214') & (ltm_irq | r2y_irq | cnr_irq)


def check_buffer_readers(q, qmp):
    # V3.7's table gives 0x16688000 for category 9. Its observed buffer 0
    # uses the same trigger and three parameter words as category 1.
    first, last = 0x16649000, 0x1664dc00
    cat2, cat9 = 0x16651000, 0x16689000

    def words(base):
        return tuple(q(f'readl {base + i * 4:#x}') for i in range(4))

    idle = (2, 0, 0, 0)
    for base, params in ((first, (11, 12, 13)), (last, (21, 22, 23)),
                         (cat2, (41, 42, 43)), (cat9, (31, 32, 33))):
        assert words(base) == idle, f'buffer reader {base:#x} is not idle'
        for i, value in enumerate(params, start=1):
            q(f'writel {base + i * 4:#x} {value}')

    q(f'writel {first:#x} 1')
    assert words(cat2) == (2, 41, 42, 43)
    q(f'writel {cat2:#x} 1')
    assert words(cat2) == (3, 41, 42, 43)

    # Static RAW processing programs independent source views for SRO.
    for slot in (0, 1):
        descriptor = cat2 + slot * 0x400 + 0x200
        source = 0x48c9c0400 + slot * 0x1000
        q(f'writel {descriptor:#x} 0x2004')
        q(f'writeq {descriptor + 0x10:#x} 0x919380800')
        q(f'writeq {descriptor + 0x20:#x} {source:#x}')
        q(f'writel {descriptor + 0x28:#x} 0x1e74800')
        q(f'writel {descriptor + 0x2c:#x} 0x3e00')
        assert q(f'readl {descriptor:#x}') == 0x2004
        assert q(f'readq {descriptor + 0x10:#x}') == 0x919380800
        assert q(f'readq {descriptor + 0x20:#x}') == source
        assert q(f'readl {descriptor + 0x28:#x}') == 0x1e74800
        assert q(f'readl {descriptor + 0x2c:#x}') == 0x3e00
    assert q(f'readq {cat2 + 0x220:#x}') == 0x48c9c0400
    assert q(f'readq {cat2 + 0xa20:#x}') == 0
    assert q(f'readq {first + 0x220:#x}') == 0
    assert words(cat9) == (2, 31, 32, 33)
    q(f'writel {cat9:#x} 1')
    q(f'writel {cat9 + 12:#x} 34')
    assert words(cat9) == (3, 31, 32, 34)
    q(f'writel {cat9:#x} 0')
    assert words(cat9) == (2, 31, 32, 34)
    q(f'writel {cat9:#x} 1')

    # Only the four observed words are claimed by this device.
    region = '/machine/s5m2.addrconv-br9[0]'
    assert qmp('qom-get', path=region, property='addr') == cat9
    assert qmp('qom-get', path=region, property='size') == 16
    for addr in (cat9 - 4, cat9 + 16, cat9 + 0x400, cat9 + 0x2000):
        q(f'writel {addr:#x} 1')
        assert q(f'readl {addr:#x}') == 0, f'unexpected register at {addr:#x}'
    assert words(first) == (3, 11, 12, 13)
    assert words(last) == (2, 21, 22, 23)
    assert words(cat9) == (3, 31, 32, 34)

    qmp('system_reset')
    deadline = time.monotonic() + 5
    while q(f'readl {cat9:#x}') != 2 and time.monotonic() < deadline:
        time.sleep(.02)
    for base in (first, last, cat2, cat9):
        assert words(base) == idle, f'buffer reader {base:#x} did not reset'
    for descriptor in (cat2 + 0x200, cat2 + 0x600):
        assert q(f'readl {descriptor:#x}') == 0
        assert q(f'readq {descriptor + 0x20:#x}') == 0
        assert q(f'readl {descriptor + 0x2c:#x}') == 0


def check_sensor_p2m(q, qmp):
    channels = [0x16006800 + ch * 0x100 for ch in range(8)]
    pwch0 = 0x16007000
    for reg in channels:
        assert q(f'readl {reg:#x}') == 2
        q(f'writel {reg:#x} 0x101')
        assert q(f'readl {reg:#x}') == 1
    assert q(f'readl {pwch0:#x}') == 2

    for ch, reg in enumerate(channels):
        q(f'writel {reg:#x} {2 if ch % 2 else 0}')
        assert q(f'readl {reg:#x}') == 2
        if ch < 7:
            assert q(f'readl {channels[ch + 1]:#x}') == 1
    reg = channels[-1]
    q(f'writeq {reg + 0x68:#x} 0x123456789abcdef0')
    assert q(f'readq {reg + 0x68:#x}') == 0x123456789abcdef0
    assert q(f'readq {channels[0] + 0x68:#x}') == 0
    q(f'writel {reg:#x} 1')
    qmp('system_reset')
    deadline = time.monotonic() + 5
    while q(f'readl {reg:#x}') != 2 and time.monotonic() < deadline:
        time.sleep(.02)
    assert q(f'readl {reg:#x}') == 2
    assert q(f'readq {reg + 0x68:#x}') == 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--qemu', type=Path, default=DEFAULT_QEMU)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='s5m2-isp-', dir='/tmp') as tmp:
        ldcha_grid = bytes(range(251)) * (0x3f000 // 251) + bytes(range(0x3f000 % 251))
        (Path(tmp) / '6008x4008-10030755.grid').write_bytes(ldcha_grid)
        (Path(tmp) / '1284x860-10091f33.grid').write_bytes(b'truncated')
        env = {'S5M2_ISP_EXPERIMENTAL': '1', 'S5M2_SENSOR_SYNC': '1',
               'S5M2_LDCHA_GRIDS': tmp, 'S5M2_DCE_IDENTITY': '1'}
        with machine(args.qemu.resolve(), Path(tmp)) as (q, qmp):
            # V3.7 reads both channels on each SRO pipe when leaving live view.
            def sro_pipes(offset):
                return tuple(q(f'readl {base + offset:#x}') for base in (0x16100000, 0x16108000))

            for offset in (0x3c00, 0x3d00):
                assert sro_pipes(offset) == (2, 2)
                q(f'writel {0x16108000 + offset:#x} 1')
                assert sro_pipes(offset) == (2, 1)
                q(f'writel {0x16110000 + offset:#x} 2')
                assert sro_pipes(offset) == (2, 2)
            for ch in range(8):
                reg = 0x16007000 + 0x100 * ch
                assert q(f'readl {reg:#x}') == 2
            # The stock front end polls each block before returning its buffer.
            for reg, start, running, stopped in (
                (0x16007800, 1, 1, 2), (0x162c0004, 1, 3, 2),
                (0x16240008, 1, 1, 2), (0x16220800, 0x100, 0x100, 0x200),
                (0x16200200, 1, 1, 2), (0x16100400, 1, 1, 2),
                (0x16649000, 1, 3, 2), (0x16649400, 1, 3, 2),
                (0x16641000, 1, 3, 2),
            ):
                assert q(f'readl {reg:#x}') == stopped
                q(f'writel {reg:#x} {start:#x}')
                assert q(f'readl {reg:#x}') == running
                q(f'writel {reg:#x} 0')
                assert q(f'readl {reg:#x}') == stopped

            qmp('cont')
            check_sensor_p2m(q, qmp)
            check_r2y(q, qmp)
            check_sro(q, qmp)
            check_ltm(q, qmp)
            check_sro_prch(q, qmp)
            for slot in range(8):
                reg = 0x16641000 + slot * 0x400
                assert q(f'readl {reg:#x}') == 2
                q(f'writel {reg + 4:#x} {0x140 + slot:#x}')
                q(f'writel {reg + 8:#x} 0x1f80')
                q(f'writel {reg + 12:#x} 1')
                q(f'writel {reg:#x} 1')
            for slot in range(8):
                reg = 0x16641000 + slot * 0x400
                assert [q(f'readl {reg + off:#x}') for off in (0, 4, 8, 12)] == [
                    3, 0x140 + slot, 0x1f80, 1]
            assert q('readl 0x16649004') == 0
            assert q('readl 0x16643000') == 0

        with machine(args.qemu.resolve(), Path(tmp), env) as (q, qmp):
            check(q, qmp)
            check_ldcha(q, ldcha_grid)
            check_ipu_versions(q)
            check_dce(q)
            check_buffer_readers(q, qmp)
            check_sensor_receiver(q, qmp)
            check_sensor_flags(q, qmp)
        check_sro_pwch(args.qemu.resolve(), Path(tmp))
    print('PASS: F_B2R/TDNR, SRO/LTM/R2Y/CNR DMA, STU/LDCHA DMA, IPU/DCE, SEN.P2M, '
          'frame configuration, '
          'zoom ports, reset, IEFW SRAM, buffer readers, sensor PHY, SLVS-EC and sensor W1C.')


if __name__ == '__main__':
    main()
