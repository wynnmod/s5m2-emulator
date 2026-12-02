#!/usr/bin/env python3
"""Create a sparse 4 GiB SDHC image with an MBR and a FAT32 volume for the S5M2."""

import argparse
from contextlib import nullcontext
from datetime import datetime
import os
from pathlib import Path
import struct
import tempfile


SECTOR_SIZE = 512
DISK_SECTORS = 8 * 1024 * 1024
PARTITION_START = 8192
VOLUME_SECTORS = DISK_SECTORS - PARTITION_START
CLUSTER_SECTORS = 64
CLUSTER_BYTES = CLUSTER_SECTORS * SECTOR_SIZE
# The V3.7 formatter places the first FAT at LBA 14338 and the root at 16384.
RESERVED_SECTORS = 6146
FAT_COUNT = 2
FAT_SECTORS = 1023
DATA_START = PARTITION_START + RESERVED_SECTORS + FAT_COUNT * FAT_SECTORS
VOLUME_LABEL = b'LUMIX      '
SIGNATURE = b'\x55\xaa'
PHOTO_PATH = 'DCIM/100_PANA/P1000001.JPG'


def partition_chs(lba):
    cylinder, offset = divmod(lba, 255 * 63)
    head, sector = divmod(offset, 63)
    return bytes((head, (sector + 1) | ((cylinder >> 2) & 0xc0), cylinder & 0xff))


def write_volume(image):
    def write_sector(sector, data):
        image.seek(sector * SECTOR_SIZE)
        image.write(data)

    image.truncate(DISK_SECTORS * SECTOR_SIZE)
    mbr = bytearray(SECTOR_SIZE)
    struct.pack_into('<B3sB3sII', mbr, 446, 0, partition_chs(PARTITION_START),
                     0x0b, partition_chs(DISK_SECTORS - 1),
                     PARTITION_START, VOLUME_SECTORS)
    mbr[510:] = SIGNATURE
    write_sector(0, mbr)

    boot = bytearray(SECTOR_SIZE)
    boot[:11] = b'\xeb\x00\x90        '
    struct.pack_into('<HBHBHHBHHHII', boot, 11, SECTOR_SIZE, CLUSTER_SECTORS,
                     RESERVED_SECTORS, FAT_COUNT, 0, 0, 0xf8, 0, 63, 255,
                     PARTITION_START, VOLUME_SECTORS)
    # Root directory is cluster 2. FSInfo and backup boot records follow the BPB.
    struct.pack_into('<IHHIHH', boot, 36, FAT_SECTORS, 0, 0, 2, 1, 6)
    boot[64] = 0x80
    boot[66] = 0x29
    struct.pack_into('<I', boot, 67, 0x53200037)
    boot[71:82] = VOLUME_LABEL
    boot[82:90] = b'FAT32   '
    boot[510:] = SIGNATURE

    fsinfo = bytearray(SECTOR_SIZE)
    struct.pack_into('<I', fsinfo, 0, 0x41615252)
    # The camera calculates the free-cluster count when it mounts the volume.
    struct.pack_into('<III', fsinfo, 484, 0x61417272, 0xffffffff, 0xffffffff)
    fsinfo[510:] = SIGNATURE
    for sector in (PARTITION_START, PARTITION_START + 6):
        write_sector(sector, boot)
        write_sector(sector + 1, fsinfo)
        write_sector(sector + 2, bytes(510) + SIGNATURE)

    # Reserve FAT entries 0 and 1, and terminate the root directory's chain.
    fat_header = struct.pack('<III', 0x0ffffff8, 0x0fffffff, 0x0fffffff)
    for index in range(FAT_COUNT):
        write_sector(PARTITION_START + RESERVED_SECTORS + index * FAT_SECTORS,
                     fat_header)
    write_sector(DATA_START, VOLUME_LABEL + b'\x08')


def check_baseline_jpeg(photo, size):
    if photo.read(2) != b'\xff\xd8':
        raise ValueError('photo is not a JPEG')
    baseline = False
    while photo.read(1) == b'\xff':
        marker = photo.read(1)
        while marker == b'\xff':
            marker = photo.read(1)
        length = photo.read(2)
        if not marker or len(length) != 2:
            break
        length = int.from_bytes(length, 'big')
        end = photo.tell() + length - 2
        if length < 2 or end > size:
            break
        code = marker[0]
        if 0xc0 <= code <= 0xcf and code not in (0xc4, 0xc8, 0xcc):
            if code != 0xc0:
                raise ValueError('photo must use baseline JPEG encoding (SOF0)')
            frame = photo.read(6)
            if (len(frame) != 6 or frame[0] != 8 or not frame[5]
                    or length != 8 + 3 * frame[5] or not all(struct.unpack('>HH', frame[1:5]))):
                break
            baseline = True
        if code == 0xda and baseline:  # Start of scan, after the frame header.
            components = photo.read(1)
            if (not components or not components[0] or length != 6 + 2 * components[0]
                    or end + 2 > size):
                break
            # Most JPEGs end at EOI. Preserve any bytes that follow it, too.
            photo.seek(-2, os.SEEK_END)
            if photo.read(2) == b'\xff\xd9':
                photo.seek(0)
                return
            photo.seek(end)
            previous = b''
            while chunk := photo.read(1024 * 1024):
                if b'\xff\xd9' in previous + chunk:
                    photo.seek(0)
                    return
                previous = chunk[-1:]
            break
        photo.seek(end)
    raise ValueError('photo has an incomplete or invalid baseline JPEG structure')


def add_photo(image, photo):
    info = os.fstat(photo.fileno())
    clusters = (info.st_size + CLUSTER_BYTES - 1) // CLUSTER_BYTES
    # On the new volume the root is cluster 2, DCIM is 3 and 100_PANA is 4.
    if clusters > (DISK_SECTORS - DATA_START) // CLUSTER_SECTORS - 3:
        raise ValueError('photo is too large for this card')
    check_baseline_jpeg(photo, info.st_size)

    modified = datetime.fromtimestamp(info.st_mtime)
    year = min(2107, max(1980, modified.year))
    date = (year - 1980) << 9 | modified.month << 5 | modified.day
    time = modified.hour << 11 | modified.minute << 5 | modified.second // 2

    def entry(name, attr, cluster, size=0):
        row = bytearray(32)
        struct.pack_into('<11sB', row, 0, name.ljust(11, b' '), attr)
        struct.pack_into('<HHHH', row, 14, time, date, date, cluster >> 16)
        struct.pack_into('<HHHI', row, 22, time, date, cluster & 0xffff, size)
        return row

    fat = bytearray((2 + clusters) * 4)  # Entries for clusters 3, 4, 5, ...
    last_cluster = 4 + clusters
    for cluster in range(3, last_cluster + 1):
        next_cluster = cluster + 1 if 5 <= cluster < last_cluster else 0x0fffffff
        struct.pack_into('<I', fat, (cluster - 3) * 4, next_cluster)
    for index in range(FAT_COUNT):
        sector = PARTITION_START + RESERVED_SECTORS + index * FAT_SECTORS
        image.seek(sector * SECTOR_SIZE + 3 * 4)
        image.write(fat)

    data = DATA_START * SECTOR_SIZE
    image.seek(data + 32)  # After the root's volume-label entry.
    image.write(entry(b'DCIM', 0x10, 3))
    image.seek(data + CLUSTER_BYTES)
    image.write(entry(b'.', 0x10, 3) + entry(b'..', 0x10, 0) + entry(b'100_PANA', 0x10, 4))
    image.seek(data + 2 * CLUSTER_BYTES)
    image.write(entry(b'.', 0x10, 4) + entry(b'..', 0x10, 3)
                + entry(b'P1000001JPG', 0x20, 5, info.st_size))
    image.seek(data + 3 * CLUSTER_BYTES)
    remaining = info.st_size
    while remaining:
        chunk = photo.read(min(remaining, 1024 * 1024))
        if not chunk:
            raise ValueError('photo was truncated while copying')
        image.write(chunk)
        remaining -= len(chunk)
    if photo.read(1):
        raise ValueError('photo grew while copying')


def default_card():
    root = Path(__file__).resolve().parents[2]
    image = root / 'work/sd/slot1.raw'
    if not image.exists():
        image.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(dir=image.parent) as pending:
            write_volume(pending)
            with (root / 'emulator/tests/fixtures/P1000001.JPG').open('rb') as photo:
                add_photo(pending, photo)
            pending.flush()
            try:
                os.link(pending.name, image)
            except FileExistsError:
                pass  # Another launcher published its complete card first.
    if not image.is_file() or image.stat().st_size != DISK_SECTORS * SECTOR_SIZE:
        raise ValueError(f'expected a 4 GiB default SD image at {image}')
    return image


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('image', type=Path, nargs='?', help='new raw image file')
    parser.add_argument('--ensure-default', action='store_true',
                        help='create or reuse the default slot 1 card and print its path')
    parser.add_argument('--photo', type=Path, metavar='PATH',
                        help=f'copy a baseline JPEG unchanged to {PHOTO_PATH}')
    args = parser.parse_args()
    try:
        if args.ensure_default:
            if args.image or args.photo:
                parser.error('--ensure-default takes no image or photo')
            print(default_card())
            return
        if args.image is None:
            parser.error('an image path is required')
        if args.photo and not args.photo.is_file():
            raise ValueError(f'expected a regular JPEG file: {args.photo}')
        with (args.photo.open('rb') if args.photo else nullcontext()) as photo:
            image = args.image.open('xb')
            try:
                with image:
                    write_volume(image)
                    if photo is not None:
                        add_photo(image, photo)
            except BaseException:
                args.image.unlink()
                raise
    except (OSError, ValueError, OverflowError) as exc:
        parser.exit(1, f'{parser.prog}: {exc}\n')
    print(f'Created {args.image} (4 GiB SDHC, MBR, FAT32)')
    if args.photo:
        print(f'Copied {args.photo} to /{PHOTO_PATH}')


if __name__ == '__main__':
    main()
