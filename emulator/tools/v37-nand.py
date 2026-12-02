#!/usr/bin/env python3
"""Prepare the RTOS component and NAND image for the S5M2 V3.7 simulator."""

import argparse
import ctypes
from functools import lru_cache
import hashlib
import mmap
import os
import struct
import shlex
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import aes_pure  # noqa: E402
from upd_inspect import looks_like_table, read_header  # noqa: E402

# 更新包的载荷密钥与 Panasonic 的 5 轮 AES-CBC 变体
PAYLOAD_KEY = bytes.fromhex("f38134d9946478057dd1e0566b3b579f")
PAYLOAD_ROUNDS = 5
PAYLOAD_BASE = 0x200


PAGE_SIZE = 2048
SPARE_SIZE = 64
PAGES_PER_BLOCK = 64
BLOCK_COUNT = 2048
BLOCK_SIZE = PAGE_SIZE * PAGES_PER_BLOCK
RAW_BLOCK_SIZE = (PAGE_SIZE + SPARE_SIZE) * PAGES_PER_BLOCK
RESERVED_BLOCKS = 8
PARTITION_START = 0x80000
PARTITION_SIZE = 0xF980000
SECTOR_SIZE = 512
POSTBOOT_BASES = (
    0x11EDB6000, 0x11F3F6000, 0x11F416000, 0x11FBF6000, 0x11FC16000,
)


@lru_cache(maxsize=1)
def native_decoder():
    """Use the host C compiler when available. The pure Python path is equivalent."""
    compiler = shlex.split(os.environ.get("CC", "cc"))
    if not compiler or not shutil.which(compiler[0]):
        return None
    source = Path(__file__).with_name("v37-decode.c")
    with tempfile.TemporaryDirectory(prefix="s5m2-decode-") as temp:
        library = Path(temp) / "decoder.so"
        shared_flag = "-dynamiclib" if sys.platform == "darwin" else "-shared"
        subprocess.run([*compiler, "-O2", "-fPIC", shared_flag, str(source), "-o", str(library)],
                       check=True)
        decode = ctypes.CDLL(str(library)).v37_decode_cbc
        decode.argtypes = [ctypes.c_void_p, ctypes.c_size_t, ctypes.c_char_p, ctypes.c_char_p]
        decode.restype = None
        return decode


def load_partition(update, entry, cache):
    """取一个分区的**明文**。

    更新包里 flags=3 的载荷是密文（AES-CBC，5 轮变体），
    相机写 NAND 前会解密；flags=2 的本来就是明文。二者在包内的位置都是
    ``0x200 + addrA``，解出来的明文就是应写入 NAND 的字节（postboot 的
    ``LOAD`` 头本来就在明文开头，不需要再造）。
    """
    name = entry["name"]
    size = entry["size"]
    want = entry["sha256"]
    cached = cache / f"{name}.bin"
    if cached.is_file():
        data = bytearray(cached.read_bytes())
        if len(data) == size and hashlib.sha256(bytes(data)).hexdigest() == want:
            return data
    start = PAYLOAD_BASE + int(entry["addr_a"], 16)
    with update.open("rb") as handle:
        handle.seek(start)
        raw = handle.read(size)
    if len(raw) != size:
        raise ValueError(f"{name}: 更新包读取越界")
    if entry["flags"] == 3:
        iv = bytes.fromhex(entry["nonce"])[:16]
        if size % 16:
            raise ValueError(f"{name}: invalid CBC block length")
        decode = native_decoder()
        if decode is None:
            data = bytearray(aes_pure.cbc_decrypt(PAYLOAD_KEY, iv, raw, PAYLOAD_ROUNDS))
        else:
            data = bytearray(raw)
            decode((ctypes.c_ubyte * size).from_buffer(data), size, PAYLOAD_KEY, iv)
    else:
        data = bytearray(raw)
    if hashlib.sha256(bytes(data)).hexdigest() != want:
        raise ValueError(f"{name}: 明文 SHA-256 不符")
    cache.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=cache, delete=False) as pending:
        try:
            pending.write(data)
            pending.close()
            os.replace(pending.name, cached)
        finally:
            Path(pending.name).unlink(missing_ok=True)
    return data


def loader1_mbr():
    # The V3.7 installer reserves the first logical block for the MBR. Each
    # 1024 physical blocks contributes 1000 logical blocks to the FTL.
    # Its second partition stores the results of cold DDR calibration.
    limits = (0x100, 0x78000, 0x7d000, 0x7d000, 0x7d000)
    mbr = bytearray(b"\xff" * BLOCK_SIZE)
    mbr[:SECTOR_SIZE] = bytes(SECTOR_SIZE)

    def chs(sector):
        cylinder, rest = divmod(sector, 255 * 63)
        head, track_sector = divmod(rest, 63)
        return bytes((head, (track_sector + 1) | ((cylinder >> 2) & 0xc0), cylinder & 0xff))

    for i, (first, end) in enumerate(zip(limits, limits[1:])):
        struct.pack_into("<B3sB3sII", mbr, 446 + i * 16,
                         0, chs(first), 0xff, chs(end - 1), first, end - first)
    mbr[510:512] = b"\x55\xaa"
    return mbr


def collect_blocks(update, components, *, loader1_boot=False):
    with update.open("rb") as source, mmap.mmap(source.fileno(), 0, access=mmap.ACCESS_READ) as image:
        entries = looks_like_table(image, 0x2EC, 58)
        if (read_header(image)["model_id"] != "MC8223" or not entries or
                len(entries) != 58 or entries[6]["name"] != "compress_pr"):
            raise ValueError("expected the S5M2 V3.7 update directory")

    if loader1_boot:
        mbr = loader1_mbr()
        first_sector, sector_count = struct.unpack_from("<II", mbr, 454)
        partition_start = first_sector * SECTOR_SIZE
        partition_size = sector_count * SECTOR_SIZE
    else:
        partition_start, partition_size = PARTITION_START, PARTITION_SIZE
        mbr = bytearray(BLOCK_SIZE)
        struct.pack_into("<B3xII", mbr, 0x1C2, 0x0B,
                         partition_start // SECTOR_SIZE, partition_size // SECTOR_SIZE)
        mbr[0x1FE:0x200] = b"\x55\xaa"
        mbr[PAGE_SIZE:] = b"\xff" * (BLOCK_SIZE - PAGE_SIZE)
    blocks = {0: mbr}

    # The program partition also supplies a load table and ancillary data
    # that the application reads from NAND after the kernel has started.
    # Direct-boot mode stages compress_pr separately. Stock Loader1 also
    # needs this component on the medium at its update-directory address.
    cache = Path(os.environ.get("S5M2_PLAIN_CACHE",
                                ROOT / "work" / "nand" / "plain"))
    if loader1_boot:
        if entries[1]["name"] != "loader1":
            raise ValueError("expected the V3.7 Loader1 boot partition")
        # QEMU starts from this partition in SRAM, before it can access NAND.
        load_partition(update, entries[1], cache)
    component = components / "06_compress_pr.bin"
    if not component.is_file():
        payload = load_partition(update, entries[6], cache)
        components.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(dir=components) as pending:
            pending.write(payload)
            pending.flush()
            try:
                os.link(pending.name, component)
            except FileExistsError:
                if not component.is_file():
                    raise
        del payload

    for index in range(5, len(entries)):
        if index in (6, 57) and not loader1_boot:
            continue
        entry = entries[index]
        if not entry["size"]:
            continue
        data = load_partition(update, entry, cache)
        address = partition_start + int(entry["addr_b"], 16) - PARTITION_START
        if len(data) != entry["size"] or not partition_start <= address:
            raise ValueError(f"{entry['name']}: unexpected V3.7 partition size or address")
        if address + len(data) > partition_start + partition_size:
            raise ValueError(f"{entry['name']}: partition exceeds simulated NAND")

        if 7 <= index < 7 + len(POSTBOOT_BASES):
            valid_end, data_address, zero_end, load_address = struct.unpack_from(
                "<QQQQ", data, 0x10
            )
            if load_address != POSTBOOT_BASES[index - 7] or not (
                    0x120F96000 <= data_address <= valid_end <= zero_end <= 0x122456000):
                raise ValueError(f"{entry['name']}: unexpected postboot load header")

        offset = 0
        while offset < len(data):
            block, position = divmod(address + offset, BLOCK_SIZE)
            count = min(len(data) - offset, BLOCK_SIZE - position)
            if block not in blocks:
                blocks[block] = bytearray(b"\xff" * BLOCK_SIZE)
            blocks[block][position:position + count] = data[offset:offset + count]
            offset += count
    return blocks


def write_image(output, blocks, *, loader1_boot=False):
    erased = b"\xff" * RAW_BLOCK_SIZE
    if output.exists():
        raise FileExistsError(f"NAND output already exists: {output}")
    with tempfile.NamedTemporaryFile(dir=output.parent) as image:
        for physical in range(BLOCK_COUNT):
            logical = physical - RESERVED_BLOCKS
            if logical not in blocks:
                image.write(erased)
                continue
            data = blocks[logical]
            spare = bytearray(b"\xff" * SPARE_SIZE)
            # Keep both bad-block marker bytes erased. The FTL skips them
            # when reading the type, big-endian logical block and serial.
            serial = 0 if loader1_boot else 1
            struct.pack_into(">BHBB", spare, 2, 0, logical, serial, 0)
            # The installer writes the tag on page zero. Preserve both tags
            # for callers using the original direct-boot image.
            tag_pages = 1 if loader1_boot else 2
            for offset in range(0, BLOCK_SIZE, PAGE_SIZE):
                image.write(data[offset:offset + PAGE_SIZE])
                image.write(spare if offset < tag_pages * PAGE_SIZE
                             else erased[:SPARE_SIZE])
        image.flush()
        os.link(image.name, output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("update", type=Path, help="local S5m2_V37.bin update")
    parser.add_argument("components", type=Path,
                        help="directory for the boot component 06_compress_pr.bin")
    parser.add_argument("output", type=Path, help="new raw NAND image to create")
    parser.add_argument("--loader1-boot", action="store_true",
                        help="cache the original Loader1 and build NAND with the V3.7 installer layout and RTOS payload")
    args = parser.parse_args()
    try:
        blocks = collect_blocks(args.update, args.components, loader1_boot=args.loader1_boot)
        write_image(args.output, blocks, loader1_boot=args.loader1_boot)
    except (OSError, ValueError, struct.error, subprocess.CalledProcessError) as error:
        parser.exit(1, f"{error}\n")
    print(f"{args.output}: {BLOCK_COUNT * RAW_BLOCK_SIZE} bytes, {len(blocks)} mapped blocks")


if __name__ == "__main__":
    main()
