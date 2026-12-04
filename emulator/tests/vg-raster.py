#!/usr/bin/env python3
"""Verify GC355 path winding and fractional coverage without guest firmware."""

from pathlib import Path
import struct
import tempfile

from s5m2_qtest import DEFAULT_QEMU, machine


GPU = 0x16E00000
COMMANDS = 0x419000000
SURFACE = 0x420000000
STRIDE = 64


def vg_address(address):
    return 0x80000000 | (address & 0x7fffffff)


def rectangle(left, top, right, bottom, reverse=False):
    corners = [(left, top), (right, top), (right, bottom), (left, bottom)]
    if reverse:
        corners.reverse()
    return b"".join(struct.pack("<Iff", 2 if i == 0 else 4, *point)
                    for i, point in enumerate(corners))


def check_raster(q):
    def write(address, data):
        q(f"write {address:#x} {len(data)} 0x{data.hex()}")

    def register(offset, value):
        q(f"writel {GPU + offset:#x} {value:#x}")

    def pixel(x, y):
        return q(f"readl {SURFACE + y * STRIDE + x * 4:#x}")

    def draw(control):
        write(SURFACE, bytes(STRIDE * 8))
        register(0x2800, control)
        register(0x504, len(stream) // 8)

    path = (rectangle(1.25, 1.25, 8.25, 7.25)
            + rectangle(4.25, 1.25, 11.25, 7.25)
            + rectangle(2, 3, 4, 6, reverse=True)
            + bytes(8))
    stream = struct.pack("<II", 0x40000000 | (len(path) // 8), 0) + path + bytes(8)
    write(COMMANDS, stream)
    register(0x500, vg_address(COMMANDS))
    register(0x2808, 0xffdcdcdc)
    register(0x2844, vg_address(SURFACE))
    register(0x2848, STRIDE)
    register(0x284c, (8 << 16) | 16)
    register(0x28f4, 5)
    write(GPU + 0x2900, struct.pack("<6f", 1, 0, 0, 0, 1, 0))

    draw(0x103)
    assert pixel(5, 4) == 0, "even-odd fill should leave the overlap empty"
    assert pixel(1, 1) == 0xffdcdcdc, "even-odd fill should keep center sampling"

    draw(0x113)
    assert pixel(5, 4) == 0xffdcdcdc, "non-zero fill should cover the overlap"
    assert pixel(3, 4) == 0, "opposite winding should leave a hole"
    assert pixel(1, 1) == 0x8f7b7b7b, "partial coverage should premultiply ARGB"

    def data_packet(payload):
        payload += bytes(-len(payload) % 8)
        return struct.pack("<II", 0x40000000 | (len(payload) // 8), 0) + payload

    start = (struct.pack("<IffIffIffff", 3, 2, 2, 0x25, 6, 0, 7, 0, 2, 0, 4)
             + b"\x0a")
    # Close has a one-byte opcode. Its following relative move uses the
    # first point of the closed contour as its origin.
    finish = (struct.pack("<Iff", 5, -6, 0) + b"\x01\x03\x00\x00"
              + struct.pack("<ffIffffffIffIff", 9, 0, 9, 1, 0, 2, 0, 3, 0,
                            0x45, 0, 3, 5, -3, 0) + b"\x01\x00")
    independent = struct.pack("<IffIffIffIff", 3, 0, 0, 5, 1, 0, 5, 0, 1, 5, -1, 0) + b"\0"
    stream = (data_packet(start) + data_packet(finish) + data_packet(independent)
              + bytes(8))
    write(COMMANDS, stream)
    register(0x28f4, 1)
    draw(0x103)
    assert pixel(4, 3) == 0xffdcdcdc, "relative line must continue after BREAK"
    assert pixel(10, 3) == 0, "separate relative contours must keep their gap"
    assert pixel(12, 3) == 0xffdcdcdc, "CLOSE restores the origin of a relative move"
    assert pixel(0, 0) == 0xffdcdcdc, "a new path must start at the default origin"


if __name__ == "__main__":
    with tempfile.TemporaryDirectory(prefix="s5m2-vg-", dir="/tmp") as tmp:
        with machine(DEFAULT_QEMU, Path(tmp), {"S5M2_GPU_VG": "gc355"}) as (q, _):
            check_raster(q)
    print("PASS: GC355 winding, coverage and relative paths across DATA packets.")
