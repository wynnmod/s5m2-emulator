#!/usr/bin/env python3
"""Inspect a running S5M2 over its local QMP socket."""

import argparse
import json
from pathlib import Path
import re
import socket
import struct
import tempfile


def qmp(stream, command, **arguments):
    request = {"execute": command, "arguments": arguments}
    stream.write(json.dumps(request).encode() + b"\n")
    while line := stream.readline():
        reply = json.loads(line)
        if "return" in reply:
            return reply["return"]
        if "error" in reply:
            raise RuntimeError(reply["error"]["desc"])
    raise ConnectionError("QEMU closed the monitor")


def read_physical(stream, address, size):
    with tempfile.TemporaryDirectory() as tmp:
        raw = Path(tmp) / "memory.bin"
        qmp(stream, "pmemsave", val=address, size=size, filename=str(raw))
        data = raw.read_bytes()
    if len(data) != size:
        raise ValueError(f"short physical memory read at {address:#x} ({len(data)}/{size} bytes)")
    return data


def show_isp_wait(stream):
    # V3.7 worker 0. The RAW and YC callback aggregators start at
    # 0x11d781a60 and 0x11d781af0 respectively.
    base_offset = 0x818
    words = struct.unpack("<16I", read_physical(stream, 0x417CD5110, 0x40))
    pairs = (
        ("SEN.PWCH", 0x818, 0x81c),
        ("B2B[0]",  0x830, 0x838),
        ("B2B[1]",  0x834, 0x83c),
        ("LTM",     0x840, 0x844),
        ("TDNR[0]", 0x848, 0x850),
        ("TDNR[1]", 0x84c, 0x854),
    )
    print("V3.7 IEFW worker 0 frame callback masks")
    print("callback  offsets       required    received    missing")
    for name, required_offset, received_offset in pairs:
        required = words[(required_offset - base_offset) // 4]
        received = words[(received_offset - base_offset) // 4]
        print(f"{name:<8}  +{required_offset:03x}/+{received_offset:03x}     "
              f"{required:#010x}  {received:#010x}  {required & ~received:#010x}")
    for pipe in range(2):
        settings = read_physical(stream, 0x162C0040 + pipe * 0x1000, 0x148)
        mode, layout, size = struct.unpack_from("<III", settings)
        if not size:
            continue
        y_base, c_base = struct.unpack_from("<QQ", settings, 0x120)
        pitch, = struct.unpack_from("<I", settings, 0x140)
        print(f"TDNR[{pipe}] {size & 0xffff}x{size >> 16}, "
              f"format {mode:#x}, layout {layout:#x}")
        print(f"  Y device address {y_base:#x}, stride {pitch & 0xffff:#x}")
        print(f"  C device address {c_base:#x}, stride {pitch >> 16:#x}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("socket", type=Path, help="QMP Unix socket")
    parser.add_argument("--cpu", type=int, choices=range(4),
                        help="show registers for one CPU")
    parser.add_argument("--screen", type=Path, help="write an LCD screenshot as PPM")
    parser.add_argument("--osd", action="store_true",
                        help="read the V3.7 camera app state, OSD state and clock words")
    parser.add_argument("--isp-log", type=Path, metavar="FILE",
                        help="save IEFW messages from the V3.7 trace buffer (S5M2_FW_TRACE=isp)")
    parser.add_argument("--isp-wait", action="store_true",
                        help="show V3.7 worker 0 frame callbacks and current TDNR write addresses")
    args = parser.parse_args()
    if args.screen and args.isp_log and args.screen.resolve() == args.isp_log.resolve():
        parser.error("--screen and --isp-log require different output files")

    try:
        with socket.socket(socket.AF_UNIX) as sock:
            sock.settimeout(10)
            sock.connect(str(args.socket))
            with sock.makefile("rwb", buffering=0) as stream:
                try:
                    greeting = stream.readline()
                except TimeoutError:
                    raise ConnectionError("QMP greeting timed out. Disconnect other clients "
                                          "using this socket and retry.") from None
                if not greeting:
                    raise ConnectionError("QEMU did not send a monitor greeting")
                if "QMP" not in json.loads(greeting):
                    raise ValueError("the connected socket did not identify itself as QMP")
                qmp(stream, "qmp_capabilities")
                status = qmp(stream, "query-status")
                cpus = qmp(stream, "query-cpus-fast")
                print(f"QEMU {status['status']}, {len(cpus)} CPUs")
                if args.cpu is not None:
                    if args.cpu not in {cpu["cpu-index"] for cpu in cpus}:
                        raise ValueError(f"CPU {args.cpu} is absent from this machine")
                    print(qmp(stream, "human-monitor-command", **{
                        "command-line": "info registers", "cpu-index": args.cpu,
                    }).rstrip())
                if args.osd:
                    print("Camera app state")
                    print(qmp(stream, "human-monitor-command", **{
                        "command-line": "xp /wx 0x415d9b100",
                    }).rstrip())
                    print("OSD state and clock")
                    print(qmp(stream, "human-monitor-command", **{
                        "command-line": "xp /8wx 0x4212d9f30",
                    }).rstrip())
                if args.screen:
                    path = args.screen.resolve()
                    qmp(stream, "screendump", filename=str(path), format="ppm")
                    print(path)
                if args.isp_wait:
                    show_isp_wait(stream)
                if args.isp_log:
                    messages = re.findall(rb"iefw:[\x20-\x7e]+",
                                          read_physical(stream, 0x416BB0000, 0x80000))
                    args.isp_log.write_bytes(b"".join(line + b"\n" for line in messages))
                    print(f"{len(messages)} IEFW messages in {args.isp_log.resolve()}")
    except (OSError, RuntimeError, ValueError) as exc:
        parser.exit(1, f"observe-camera: {exc}\n")


if __name__ == "__main__":
    main()
