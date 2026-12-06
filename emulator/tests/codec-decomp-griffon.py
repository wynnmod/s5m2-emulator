#!/usr/bin/env python3
"""Exercise the S5M2 CODEC_DECOMP DMA engine and CODEC_GRIFFON register skeleton."""

import argparse
from pathlib import Path
import random
import shutil
import subprocess
import sys
import tempfile

from s5m2_qtest import DEFAULT_QEMU, machine

# Minimal 64x64 8-bit 4:2:0 Annex-B H.264 IDR frame (SPS + PPS + IDR, solid Y=180, U=72, V=210).
MINI_H264_64X64 = bytes.fromhex(
    '000000016742c00adc426840000003004000000c83c489e0'
    '0000000168ce03bc80'
    '000000016588843a118a00027291c000476e3800096449c9c9d75d75d75d75d75d75e0'
)

STATUS_OK = 0x0000
STATUS_ERR_INVALID_INPUT = 0x2500
STATUS_ERR_NO_FRAME = 0x2600
STATUS_ERR_NO_BACKEND = 0x2700
RESULT_OK = 0
RESULT_ERR = 2


def write_ram(q, addr, data):
    for off in range(0, len(data), 1024):
        chunk = data[off:off + 1024]
        q(f'write {addr + off:#x} {len(chunk)} 0x{chunk.hex()}')


def read_ram(q, addr, length):
    out = bytearray()
    for off in range(0, length, 1024):
        n = min(1024, length - off)
        out.extend(q(f'read {addr + off:#x} {n}').to_bytes(n, 'big'))
    return bytes(out)


def qemu_has_libavcodec(qemu_path):
    """Detect libavcodec linkage cross-platform (macOS otool -L, Linux ldd)."""
    cmds = (
        (['otool', '-L', str(qemu_path)], ['ldd', str(qemu_path)])
        if sys.platform == 'darwin'
        else (['ldd', str(qemu_path)], ['otool', '-L', str(qemu_path)])
    )
    for cmd in cmds:
        if shutil.which(cmd[0]) is None:
            continue
        try:
            out = subprocess.check_output(cmd, text=True, stderr=subprocess.DEVNULL)
            return 'libavcodec' in out
        except (OSError, subprocess.CalledProcessError):
            continue
    return False


def check_decomp(q):
    base = 0x17160000
    # Use valid addresses inside 512M RAM (0x403700000..0x423700000).
    src = 0x410100123
    dst = 0x412200456

    def reg(off, value=None):
        if value is None:
            return q(f'readl {base + off:#x}')
        q(f'writel {base + off:#x} {value:#x}')

    def write_ram(addr, data):
        for off in range(0, len(data), 1024):
            chunk = data[off:off + 1024]
            q(f'write {addr + off:#x} {len(chunk)} 0x{chunk.hex()}')

    def read_ram(addr, length):
        out = bytearray()
        for off in range(0, length, 1024):
            n = min(1024, length - off)
            out.extend(q(f'read {addr + off:#x} {n}').to_bytes(n, 'big'))
        return bytes(out)

    # Configure GICD_ICFGR for INTID 0x174..0x176 (SPI 340..342) as edge-triggered (0b10)
    # so qemu_irq_pulse latches GICD_ISPENDR cleanly in QTest.
    for intid in (0x174, 0x175, 0x176):
        icfgr = 0x0d000c00 + (intid // 16) * 4
        shift = (intid % 16) * 2
        val = q(f'readl {icfgr:#x}')
        q(f'writel {icfgr:#x} {val | (2 << shift):#x}')

    # Channel 5: exact 65,349-byte (0xFF45) payload copy (matching stock P1000003.MP4 IDR).
    payload = bytes([0x65, 0x88, 0x84, 0x09]) + random.Random(341).randbytes(0xff45 - 4)
    write_ram(src, payload)
    write_ram(dst, b'\xaa' * len(payload))

    src_hi = (src >> 28) & 0xff
    dst_hi = (dst >> 28) & 0xff
    reg(0x38c, src & 0x0fffffff)
    reg(0x394, dst & 0x0fffffff)
    reg(0x390, len(payload))
    reg(0x388, 0)
    reg(0x384, len(payload))
    reg(0x118, (dst_hi << 12) | (src_hi << 4))
    reg(0x548, 0)
    reg(0x100, 1)  # Mark running before GO; must clear to idle on completion.
    reg(0x380, 1)

    assert (reg(0x380) & 1) == 0, 'CH5 CTRL bit 0 did not auto-clear'
    assert reg(0x398) == len(payload), f'CH5 XFER_CNT mismatch: {reg(0x398):#x}'
    assert reg(0x39c) == 0, 'CH5 ERR set on valid transfer'
    assert (reg(0x100) & 1) == 0, 'CH5 STATUS bit 0 still busy'
    assert read_ram(dst, len(payload)) == payload, 'CH5 DMA payload mismatch'

    # Verify GIC Group1 NS and pending bit for INTID 0x175 (SPI 341).
    intid = 0x175
    igroupr = q(f'readl {0x0d000080 + (intid // 32) * 4:#x}')
    ispendr = q(f'readl {0x0d000200 + (intid // 32) * 4:#x}')
    assert igroupr & (1 << (intid % 32)), 'SPI 341 not set to Group1 NS'
    assert ispendr & (1 << (intid % 32)), 'SPI 341 did not latch pending in GIC'

    # Channel 6: len24 == 0 means 64 KiB (0x10000).
    src6 = 0x413000000
    dst6 = 0x414000000
    payload6 = random.Random(342).randbytes(0x10000)
    write_ram(src6, payload6)
    write_ram(dst6, b'\x00' * 0x10000)
    reg(0x3cc, src6 & 0x0fffffff)
    reg(0x3d4, dst6 & 0x0fffffff)
    reg(0x3d0, 0)
    reg(0x3c4, 0)
    reg(0x158, (((dst6 >> 28) & 0xff) << 12) | (((src6 >> 28) & 0xff) << 4))
    reg(0x3c0, 1)

    assert (reg(0x3c0) & 1) == 0
    assert reg(0x3d8) == 0x10000
    assert reg(0x3dc) == 0
    assert read_ram(dst6, 0x10000) == payload6
    intid6 = 0x176
    assert q(f'readl {0x0d000200 + (intid6 // 32) * 4:#x}') & (1 << (intid6 % 32))

    # Reject non-RAM MMIO source cleanly without corrupting destination.
    guard = b'\x55' * 64
    write_ram(dst6, guard)
    reg(0x38c, 0x07160000)
    reg(0x394, dst6 & 0x0fffffff)
    reg(0x390, 64)
    reg(0x118, (((dst6 >> 28) & 0xff) << 12) | (0x01 << 4))
    reg(0x380, 1)
    assert (reg(0x380) & 1) == 0
    assert reg(0x398) == 0
    assert reg(0x39c) == 1
    assert read_ram(dst6, 64) == guard


def check_griffon(q, has_ffmpeg):
    # Sub0 SPI 349/352/355 and Sub1 SPI 350/353/356 -> GIC INTID = SPI + 32.
    sub0_intids = (349 + 32, 352 + 32, 355 + 32)
    sub1_intids = (350 + 32, 353 + 32, 356 + 32)

    for core in range(3):
        base = 0x17100000 + core * 0x10000
        s0_intid = sub0_intids[core]
        s0_igroupr = 0x0d000080 + (s0_intid // 32) * 4
        s0_ispendr = 0x0d000200 + (s0_intid // 32) * 4
        s0_bit = 1 << (s0_intid % 32)

        intid = sub1_intids[core]
        igroupr_addr = 0x0d000080 + (intid // 32) * 4
        ispendr_addr = 0x0d000200 + (intid // 32) * 4
        bit = 1 << (intid % 32)

        def reg(off, value=None):
            if value is None:
                return q(f'readl {base + off:#x}')
            q(f'writel {base + off:#x} {value:#x}')

        # R/W backing store across Top, Sub0 (+0x4000) and Sub1 (+0x8000).
        reg(0x0018, 0x184)
        reg(0x001c, 0x7f)
        reg(0x4000, 0x8920)
        reg(0x4004, 0x2000)
        reg(0x8000, 0x8920)
        reg(0x8004, 0x2000)
        assert reg(0x0018) == 0x184
        assert reg(0x001c) == 0x7f
        assert reg(0x4000) == 0x8920
        assert reg(0x4004) == 0x2000
        assert reg(0x8000) == 0x8920
        assert reg(0x8004) == 0x2000

        # Auto-clear reset bits: +0x0008 bit 1, +0x00A8 bit 0.
        reg(0x0008, 0x2)
        assert (reg(0x0008) & 0x2) == 0, f'GRIFFON{core} +0x0008 bit 1 did not auto-clear'
        reg(0x00a8, 0x1)
        assert (reg(0x00a8) & 0x1) == 0, f'GRIFFON{core} +0x00A8 bit 0 did not auto-clear'

        # W1C IRQ status registers remain zero on writes when no IRQ is latched.
        reg(0x0084, 0xffff)
        assert reg(0x0084) == 0
        reg(0x00e4, 0xffff)
        assert reg(0x00e4) == 0

        # Sub1 completion state machine (no bitstream configured -> explicit error status):
        expected_empty_err = STATUS_ERR_INVALID_INPUT if has_ffmpeg else STATUS_ERR_NO_BACKEND
        reg(0x00e0, 0x3)
        reg(0x8010, 0x2d00)  # Stale status must be overwritten on completion.
        reg(0x8024, 0x0)
        reg(0x8004, 0x100)   # SUB1_CMD_GO (cmd 0x2220).

        # Must NOT assert synchronously (protects FUN_11F7CB4A0 -> FUN_11F7DE670).
        assert reg(0x00e4) == 0, f'GRIFFON{core} +0x00e4 fired synchronously'
        assert (q(f'readl {ispendr_addr:#x}') & bit) == 0, f'GRIFFON{core} Sub1 SPI fired early'

        # Advance virtual clock past 200 us delay -> +0x00e4 bit 0 & SPI asserted with error status.
        q('clock_step 1000000')
        assert reg(0x00e4) == 0x1, f'GRIFFON{core} +0x00e4 expected 0x1, got {reg(0x00e4):#x}'
        assert reg(0x8010) == expected_empty_err, (
            f'GRIFFON{core} +0x8010 expected {expected_empty_err:#x}, got {reg(0x8010):#x}'
        )
        assert reg(0x8014) == 0, f'GRIFFON{core} +0x8014 should be 0 on failed Sub1'
        assert reg(0x8024) == RESULT_ERR, f'GRIFFON{core} +0x8024 expected error result'
        assert reg(0x8104) == 0, f'GRIFFON{core} +0x8104 should be 0 on failed Sub1'
        assert reg(0x813c) == 0, f'GRIFFON{core} +0x813c should be 0 on failed Sub1'
        assert reg(0x81b8) == 0, f'GRIFFON{core} +0x81b8 should be 0 on failed Sub1'
        assert reg(0x85b0) == 0, f'GRIFFON{core} +0x85b0 should be 0 on failed Sub1'
        assert reg(0x85b8) == 0, f'GRIFFON{core} +0x85b8 should be 0 on failed Sub1'
        assert q(f'readl {igroupr_addr:#x}') & bit, f'GRIFFON{core} Sub1 SPI not Group1 NS'
        assert q(f'readl {ispendr_addr:#x}') & bit, f'GRIFFON{core} Sub1 SPI not pending'

        # W1C clear +0x00e4 -> status clears and level-sensitive SPI drops.
        reg(0x00e4, 0x1)
        assert reg(0x00e4) == 0, f'GRIFFON{core} +0x00e4 did not clear on W1C'
        assert (q(f'readl {ispendr_addr:#x}') & bit) == 0, f'GRIFFON{core} Sub1 SPI stayed high after W1C'

        # Pending Sub1 timer is cancelled cleanly by Sub1 reset kick (+0x00a8 bit 0).
        reg(0x8004, 0x100)
        reg(0x00a8, 0x1)
        q('clock_step 1000000')
        assert reg(0x00e4) == 0, f'GRIFFON{core} reset did not cancel pending Sub1 timer'

        # Sub0 completion state machine (SPI 349/352/355, no decoded frame -> explicit error):
        expected_sub0_err = expected_empty_err
        reg(0x0080, 0x3)
        reg(0x008c, 0x5)     # Stale aux status must clear to 0 (FUN_11F481A20).
        reg(0x4010, 0x0)
        reg(0x4024, 0x0)
        reg(0x4004, 0x100)   # SUB0_CMD_GO (cmd 0x2120).

        # Must NOT assert synchronously (protects FUN_11F7C8C50 -> FUN_11F7DE650).
        assert reg(0x0084) == 0, f'GRIFFON{core} +0x0084 fired synchronously'
        assert (q(f'readl {s0_ispendr:#x}') & s0_bit) == 0, f'GRIFFON{core} Sub0 SPI fired early'

        q('clock_step 1000000')
        assert reg(0x0084) == 0x1, f'GRIFFON{core} +0x0084 expected 0x1, got {reg(0x0084):#x}'
        assert reg(0x008c) == 0, f'GRIFFON{core} +0x008c not cleared on Sub0 completion'
        assert reg(0x4010) == expected_sub0_err, (
            f'GRIFFON{core} +0x4010 expected {expected_sub0_err:#x}, got {reg(0x4010):#x}'
        )
        assert reg(0x4014) == 0, f'GRIFFON{core} +0x4014 should be 0 on failed Sub0'
        assert reg(0x4024) == RESULT_ERR, f'GRIFFON{core} +0x4024 expected error result'
        assert q(f'readl {s0_igroupr:#x}') & s0_bit, f'GRIFFON{core} Sub0 SPI not Group1 NS'
        assert q(f'readl {s0_ispendr:#x}') & s0_bit, f'GRIFFON{core} Sub0 SPI not pending'

        # W1C clear +0x0084 -> status clears and level-sensitive SPI drops.
        reg(0x0084, 0x1)
        assert reg(0x0084) == 0, f'GRIFFON{core} +0x0084 did not clear on W1C'
        assert (q(f'readl {s0_ispendr:#x}') & s0_bit) == 0, f'GRIFFON{core} Sub0 SPI stayed high after W1C'

        # Pending Sub0 timer is cancelled cleanly by Sub0 reset kick (+0x0008 bit 1).
        reg(0x4004, 0x100)
        reg(0x0008, 0x2)
        q('clock_step 1000000')
        assert reg(0x0084) == 0, f'GRIFFON{core} reset did not cancel pending Sub0 timer'

    # Helper to submit Sub1/Sub0 on GRIFFON0.
    base = 0x17100000
    stride = 256
    y_size = stride * 64
    uv_size = stride * 32

    def submit_sub1(in_pa, in_len):
        in_end = in_pa + in_len if in_len > 0 else 0
        hi = (((in_end >> 32) & 0x7) << 16) | ((in_pa >> 32) & 0x7) if in_len > 0 else 0
        q(f'writel {base + 0x00b0:#x} {in_pa & 0xffffffff:#x}')
        q(f'writel {base + 0x00c0:#x} {in_end & 0xffffffff:#x}')
        q(f'writel {base + 0x00dc:#x} {hi:#x}')
        q(f'writel {base + 0x00e0:#x} 0x3')
        q(f'writel {base + 0x8004:#x} 0x100')
        q('clock_step 1000000')
        assert q(f'readl {base + 0x00e4:#x}') == 0x1
        q(f'writel {base + 0x00e4:#x} 0x1')

    def submit_sub0(y_addr, uv_addr):
        hi = 0x07770000 | (((uv_addr >> 32) & 0x7) << 4) | ((y_addr >> 32) & 0x7)
        q(f'writel {base + 0x0020:#x} {y_addr & 0xffffffff:#x}')
        q(f'writel {base + 0x0024:#x} {uv_addr & 0xffffffff:#x}')
        q(f'writel {base + 0x0070:#x} {hi:#x}')
        q(f'writel {base + 0x0080:#x} 0x3')
        q(f'writel {base + 0x4004:#x} 0x100')
        q('clock_step 1000000')
        assert q(f'readl {base + 0x0084:#x}') == 0x1
        q(f'writel {base + 0x0084:#x} 0x1')

    in_pa = 0x415000000
    y_out = 0x416000000
    uv_out = y_out + y_size  # 0x416004000
    write_ram(q, in_pa, MINI_H264_64X64)

    if has_ffmpeg:
        # 1. Valid 64x64 H.264 IDR decode -> NV12 DDR writeback.
        write_ram(q, y_out, b'\x00' * y_size)
        write_ram(q, uv_out, b'\x00' * uv_size)
        submit_sub1(in_pa, len(MINI_H264_64X64))
        assert q(f'readl {base + 0x8010:#x}') == STATUS_OK
        assert q(f'readl {base + 0x8014:#x}') == 0x00270000
        assert q(f'readl {base + 0x8024:#x}') == RESULT_OK
        # Dynamic 64x64 8-bit header metadata: (64/16-1)=3 -> 0x03030040.
        pic_size = q(f'readl {base + 0x8104:#x}')
        assert pic_size == 0x03030040, f'Dynamic +0x8104 expected 0x03030040, got {pic_size:#x}'
        assert q(f'readl {base + 0x813c:#x}') == 0
        assert q(f'readl {base + 0x81b8:#x}') == 0x20000000
        assert q(f'readl {base + 0x85b0:#x}') == len(MINI_H264_64X64)
        assert q(f'readl {base + 0x85b8:#x}') == 0x2000

        submit_sub0(y_out, uv_out)
        assert q(f'readl {base + 0x4010:#x}') == STATUS_OK
        assert q(f'readl {base + 0x4014:#x}') == 0x00200000
        assert q(f'readl {base + 0x4024:#x}') == RESULT_OK
        assert q(f'readl {base + 0x008c:#x}') == 0

        y_row0 = read_ram(q, y_out, 64)
        y_row32 = read_ram(q, y_out + 32 * stride, 64)
        uv_row0 = read_ram(q, uv_out, 64)
        uv_row16 = read_ram(q, uv_out + 16 * stride, 64)
        assert all(abs(px - 180) <= 6 for px in y_row0), f'Y row0 mismatch: {list(y_row0[:8])}'
        assert all(abs(px - 180) <= 6 for px in y_row32), f'Y row32 mismatch: {list(y_row32[:8])}'
        assert all(abs(uv_row0[i] - 72) <= 6 and abs(uv_row0[i + 1] - 210) <= 6
                   for i in range(0, 64, 2)), f'UV row0 mismatch: {list(uv_row0[:8])}'
        assert all(abs(uv_row16[i] - 72) <= 6 and abs(uv_row16[i + 1] - 210) <= 6
                   for i in range(0, 64, 2)), f'UV row16 mismatch: {list(uv_row16[:8])}'

        # 2. Regression: valid frame followed by empty (zero-length) input must fail
        #    and MUST NOT write the previous frame into the new output buffer.
        y_out2 = 0x416010000
        uv_out2 = y_out2 + y_size
        y_canary2 = b'\xa5' * y_size
        uv_canary2 = b'\x5a' * uv_size
        write_ram(q, y_out2, y_canary2)
        write_ram(q, uv_out2, uv_canary2)

        submit_sub1(0, 0)
        assert q(f'readl {base + 0x8010:#x}') == STATUS_ERR_INVALID_INPUT
        assert q(f'readl {base + 0x8014:#x}') == 0
        assert q(f'readl {base + 0x8024:#x}') == RESULT_ERR
        assert q(f'readl {base + 0x8104:#x}') == 0
        assert q(f'readl {base + 0x85b0:#x}') == 0

        submit_sub0(y_out2, uv_out2)
        assert q(f'readl {base + 0x4010:#x}') == STATUS_ERR_INVALID_INPUT
        assert q(f'readl {base + 0x4014:#x}') == 0
        assert q(f'readl {base + 0x4024:#x}') == RESULT_ERR
        assert read_ram(q, y_out2, y_size) == y_canary2, 'Stale frame leaked into Y buffer after empty input'
        assert read_ram(q, uv_out2, uv_size) == uv_canary2, 'Stale frame leaked into UV buffer after empty input'

        # 3. Regression: valid frame followed by all-zero buffer must also fail
        #    and leave the new output buffer untouched.
        submit_sub1(in_pa, len(MINI_H264_64X64))
        assert q(f'readl {base + 0x8010:#x}') == STATUS_OK

        zero_in_pa = 0x415010000
        y_out3 = 0x416020000
        uv_out3 = y_out3 + y_size
        y_canary3 = b'\x3c' * y_size
        uv_canary3 = b'\xc3' * uv_size
        write_ram(q, zero_in_pa, b'\x00' * 128)
        write_ram(q, y_out3, y_canary3)
        write_ram(q, uv_out3, uv_canary3)

        submit_sub1(zero_in_pa, 128)
        assert q(f'readl {base + 0x8010:#x}') == STATUS_ERR_INVALID_INPUT
        assert q(f'readl {base + 0x8014:#x}') == 0
        assert q(f'readl {base + 0x8024:#x}') == RESULT_ERR
        assert q(f'readl {base + 0x8104:#x}') == 0
        assert q(f'readl {base + 0x85b0:#x}') == 0

        submit_sub0(y_out3, uv_out3)
        assert q(f'readl {base + 0x4010:#x}') == STATUS_ERR_INVALID_INPUT
        assert q(f'readl {base + 0x4014:#x}') == 0
        assert q(f'readl {base + 0x4024:#x}') == RESULT_ERR
        assert read_ram(q, y_out3, y_size) == y_canary3, 'Stale frame leaked into Y buffer after zeroed input'
        assert read_ram(q, uv_out3, uv_size) == uv_canary3, 'Stale frame leaked into UV buffer after zeroed input'

        # 4. Regression: valid frame followed by SPS+PPS-only bitstream (valid Annex-B
        #    headers but decoder produces no picture) must report NO_FRAME and leave
        #    the new output buffer untouched.
        submit_sub1(in_pa, len(MINI_H264_64X64))
        assert q(f'readl {base + 0x8010:#x}') == STATUS_OK

        sps_pps_only = MINI_H264_64X64[:33]
        hdr_only_pa = 0x415020000
        y_out4 = 0x416030000
        uv_out4 = y_out4 + y_size
        y_canary4 = b'\x69' * y_size
        uv_canary4 = b'\x96' * uv_size
        write_ram(q, hdr_only_pa, sps_pps_only)
        write_ram(q, y_out4, y_canary4)
        write_ram(q, uv_out4, uv_canary4)

        submit_sub1(hdr_only_pa, len(sps_pps_only))
        hdr_only_st = q(f'readl {base + 0x8010:#x}')
        assert hdr_only_st in (STATUS_ERR_INVALID_INPUT, STATUS_ERR_NO_FRAME), (
            f'Expected error status for SPS+PPS-only input, got {hdr_only_st:#x}'
        )
        assert q(f'readl {base + 0x8014:#x}') == 0
        assert q(f'readl {base + 0x8024:#x}') == RESULT_ERR
        assert q(f'readl {base + 0x8104:#x}') == 0
        assert q(f'readl {base + 0x85b0:#x}') == 0

        submit_sub0(y_out4, uv_out4)
        assert q(f'readl {base + 0x4010:#x}') == hdr_only_st
        assert q(f'readl {base + 0x4014:#x}') == 0
        assert q(f'readl {base + 0x4024:#x}') == RESULT_ERR
        assert read_ram(q, y_out4, y_size) == y_canary4, 'Stale frame leaked into Y buffer after no-frame input'
        assert read_ram(q, uv_out4, uv_size) == uv_canary4, 'Stale frame leaked into UV buffer after no-frame input'
    else:
        # Regression: no-FFmpeg build must report NO_BACKEND error on both Sub1 and Sub0
        # and leave destination buffers completely untouched.
        y_canary = b'\xa5' * y_size
        uv_canary = b'\x5a' * uv_size
        write_ram(q, y_out, y_canary)
        write_ram(q, uv_out, uv_canary)

        submit_sub1(in_pa, len(MINI_H264_64X64))
        assert q(f'readl {base + 0x8010:#x}') == STATUS_ERR_NO_BACKEND
        assert q(f'readl {base + 0x8014:#x}') == 0
        assert q(f'readl {base + 0x8024:#x}') == RESULT_ERR
        assert q(f'readl {base + 0x8104:#x}') == 0
        assert q(f'readl {base + 0x81b8:#x}') == 0
        assert q(f'readl {base + 0x85b0:#x}') == 0
        assert q(f'readl {base + 0x85b8:#x}') == 0

        submit_sub0(y_out, uv_out)
        assert q(f'readl {base + 0x4010:#x}') == STATUS_ERR_NO_BACKEND
        assert q(f'readl {base + 0x4014:#x}') == 0
        assert q(f'readl {base + 0x4024:#x}') == RESULT_ERR
        assert read_ram(q, y_out, y_size) == y_canary, 'No-FFmpeg build modified Y buffer'
        assert read_ram(q, uv_out, uv_size) == uv_canary, 'No-FFmpeg build modified UV buffer'

    # Verify core isolation.
    q('writel 0x17104010 0x11111111')
    q('writel 0x17114010 0x22222222')
    q('writel 0x17124010 0x33333333')
    assert q('readl 0x17104010') == 0x11111111
    assert q('readl 0x17114010') == 0x22222222
    assert q('readl 0x17124010') == 0x33333333


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--qemu', type=Path, default=DEFAULT_QEMU)
    parser.add_argument(
        '--backend',
        choices=('auto', 'ffmpeg', 'none'),
        default='auto',
        help='Expected decoder backend mode (auto-detect, require ffmpeg, or require no-ffmpeg).',
    )
    parser.add_argument(
        '--require-ffmpeg',
        action='store_true',
        help='Alias for --backend ffmpeg (fail if QEMU is not linked against libavcodec).',
    )
    args = parser.parse_args()
    if args.require_ffmpeg:
        if args.backend == 'none':
            parser.error('--require-ffmpeg conflicts with --backend none')
        args.backend = 'ffmpeg'

    qemu_path = args.qemu.resolve()
    detected_ffmpeg = qemu_has_libavcodec(qemu_path)
    if args.backend == 'ffmpeg':
        if not detected_ffmpeg:
            raise SystemExit(
                f'FAIL: --backend ffmpeg requested, but {qemu_path} is not linked against libavcodec'
            )
        has_ffmpeg = True
    elif args.backend == 'none':
        if detected_ffmpeg:
            raise SystemExit(
                f'FAIL: --backend none requested, but {qemu_path} is linked against libavcodec'
            )
        has_ffmpeg = False
    else:
        has_ffmpeg = detected_ffmpeg

    with tempfile.TemporaryDirectory() as tmp, machine(qemu_path, Path(tmp)) as (q, qmp):
        qmp('cont')  # Enable QEMU_CLOCK_VIRTUAL under the qtest accelerator.
        check_decomp(q)
        check_griffon(q, has_ffmpeg)
    mode = (
        'libavcodec H.264->NV12 + empty-input rejection verified'
        if has_ffmpeg
        else 'no-ffmpeg NO_BACKEND error reporting verified'
    )
    print(f'PASS: CODEC_DECOMP 36-bit DMA and CODEC_GRIFFON0..2 Sub1/Sub0 IRQ handshake ({mode})')
