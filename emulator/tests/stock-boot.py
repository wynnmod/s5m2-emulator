#!/usr/bin/env python3
"""Observe original V3.7 Loader1 booting from a modeled NAND, or run a separate U-Boot control."""

import argparse
from contextlib import ExitStack
import fcntl
from hashlib import sha256
from importlib.util import module_from_spec, spec_from_file_location
from mmap import ACCESS_READ, mmap
import os
from pathlib import Path
import re
import socket
import struct
import subprocess
import sys
import tempfile
import time
import zlib

ROOT = Path(__file__).resolve().parents[2]
TOOLS = ROOT / "emulator/tools"
sys.path.insert(0, str(TOOLS))
from s5m2_qtest import DEFAULT_QEMU, clients, connect

spec = spec_from_file_location("nand_boot", TOOLS / "prepare-nand-boot.py")
nand_boot = module_from_spec(spec)
spec.loader.exec_module(nand_boot)

UBOOT_SHA256 = "b3b0faefc57214a1e272d155c8afa8380b45489857f29360cc2ea3d979cd54ac"
STOCK_BOOTCMD = b"bootcmd=unzip 0x400200000 0x403700000; booti 0x403700000 - 0x401290000\0"
COMPONENTS = {
    2: ("u-boot.bin", 0x400180000),
    3: ("linux.gz", 0x400200000),
    4: ("linux.dtb", 0x401290000),
    5: ("rfs1.image", 0x4012a0000),
    6: ("rfs2.image", 0x4016a0000),
}
LINUX_DESTINATION = 0x403700000
START_KERNEL = b"Starting kernel ..."
SD_EVENT = re.compile(r"^(sdhci_send_command|sdcard_read_block) ", re.M)
KERNEL_PC = re.compile(r"^ PC=([a-f0-9]+) ", re.M)
RESET_VECTOR = struct.pack("<IIQ", 0x58000040, 0xd61f0000, 0x08200000)
LOADER1_SHA256 = "f2fd6cd3d04f30e4aa55068a76197068e06d6487853df872a63fb0b65522a7ad"


def extract(nand, work):
    with nand.open("rb") as source:
        fcntl.lockf(source, fcntl.LOCK_SH | fcntl.LOCK_NB)
        if source.seek(0, 2) != nand_boot.BLOCK_COUNT * nand_boot.RAW_BLOCK_SIZE:
            raise ValueError("Expected a raw S5M2 NAND image with page spare data")
        with mmap(source.fileno(), 0, access=ACCESS_READ) as raw:
            blocks = nand_boot.logical_blocks(raw)
            header = blocks.get(0)
            if header is None or raw[header + 510:header + 512] != b"\x55\xaa":
                raise ValueError("Expected an S5M2 logical NAND partition table")
            sector, count = struct.unpack_from("<II", raw, header + 454)
            start, remainder = divmod(sector * 512, nand_boot.BLOCK_SIZE)
            if not start or remainder or count * 512 < nand_boot.PROGRAM_SIZE:
                raise ValueError("Invalid NAND program partition")
            program = nand_boot.read_blocks(raw, blocks, start, nand_boot.PROGRAM_SIZE)

    loaded = []
    for index, (filename, expected_address) in COMPONENTS.items():
        address, _, sector, count = struct.unpack_from("<QQII", program, index * 32)
        start, end = sector * 512, (sector + count) * 512
        if address != expected_address or not sector or not count or end > len(program):
            raise ValueError(f"Unexpected NAND program extent for {filename}")
        path = work / filename
        path.write_bytes(program[start:end])
        loaded.append((path, address))

    uboot = loaded[0][0].read_bytes()
    if sha256(uboot).hexdigest() != UBOOT_SHA256 or STOCK_BOOTCMD not in uboot:
        raise ValueError("Expected unmodified V3.7 U-Boot and its original bootcmd")
    linux = zlib.decompress(loaded[1][0].read_bytes(), wbits=31)
    if linux[0x38:0x3c] != b"ARM\x64":
        raise ValueError("Invalid arm64 Linux Image")
    return loaded, linux


def command(args, work, loads, *, card=None, map_sram=False):
    qmp = work / "qmp"
    env = {key: value for key, value in os.environ.items() if not key.startswith("S5M2_")}
    if map_sram:
        # Enable the SRAM address window. There is no synthetic RTOS payload.
        env["S5M2_LOADER1_BOARD"] = "1"
    qemu = [args.qemu.resolve(), "-M", "s5m2", "-m", "4041M" if map_sram else "256M",
            "-smp", "4" if map_sram else "1",
            "-display", ("cocoa" if sys.platform == "darwin" else "default") if map_sram and args.observe else "none", "-monitor", "none", "-serial", "stdio", "-S",
            "-no-reboot", "-snapshot", "-qmp", f"unix:{qmp},server=on,wait=off"]
    if map_sram and args.observe:
        qemu += ["-name", "S5M2 - Stock Loader1"]
    for path, address in loads:
        qemu += ["-device", f"loader,file={path},addr={address:#x},force-raw=on"]
    qemu += ["-device", f"loader,addr={loads[0][1]:#x},cpu-num=0"]
    if card:
        filename = str(card.resolve()).replace(",", ",,")
        qemu += ["-drive", f"if=sd,index=0,file={filename},format=raw"]
    return qemu, env


def run(qemu, env, work, log_path, action, *, observe=False):
    with log_path.open("wb") as log, ExitStack() as stack:
        vm = subprocess.Popen(qemu, cwd=work, env=env, stdin=subprocess.DEVNULL,
                              stdout=log, stderr=subprocess.STDOUT)
        try:
            monitor = connect(work / "qmp", vm, stack)
            _, qmp = clients(monitor, None)
            action(qmp)
            if observe:
                qmp("cont")
                (log_path.parent / "observer.txt").write_text(f"QMP {work / 'qmp'}\nPID {vm.pid}\n")
                print("Native camera window ready. Close the QEMU window to finish.", flush=True)
                stack.close()
                vm.wait()
                return
            qmp("quit")
            if vm.wait(timeout=5):
                raise RuntimeError(f"QEMU quit failed. See {log_path}")
        finally:
            if vm.poll() is None:
                vm.terminate()
                try:
                    vm.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    vm.kill()
                    vm.wait()


def dump(qmp, address, size, file):
    qmp("pmemsave", val=address, size=size, filename=str(file))
    return file.read_bytes()


def registers(qmp, output):
    text = qmp("human-monitor-command", **{"command-line": "info registers"})
    output.write_text(text)
    found = KERNEL_PC.search(text)
    if not found:
        raise RuntimeError("QMP did not return the CPU's program counter")
    return int(found[1], 16)


def verify_uboot(args, work, output, loads, linux, card):
    qemu, env = command(args, work, loads, card=card)
    trace = output / "sd.trace"
    events = work / "sd-events"
    events.write_text("sdhci_send_command\nsdcard_read_block\n")
    qemu += ["-trace", f"events={events}", "-D", trace, "-d", "trace:sdhci_send_command,trace:sdcard_read_block"]
    log_path = output / "uart.log"
    memory = work / "memory"

    def check(qmp):
        for event in ("sdhci_send_command", "sdcard_read_block"):
            records = qmp("trace-event-get-state", name=event)
            if len(records) != 1 or records[0]["state"] != "enabled":
                raise RuntimeError(f"SD trace event is not enabled: {event}")
        if dump(qmp, LINUX_DESTINATION, 0x1000, memory) != bytes(0x1000):
            raise RuntimeError("Linux was populated before U-Boot executed")
        qmp("cont")
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline:
            if START_KERNEL in log_path.read_bytes():
                pc = registers(qmp, output / "registers.txt")
                if pc >= 0xffffff8000000000:
                    break
            time.sleep(0.15)
        else:
            raise RuntimeError(f"Stock U-Boot did not enter Linux. See {log_path}")
        qmp("stop")
        head = dump(qmp, LINUX_DESTINATION, 0x1000, memory)
        if head != linux[:0x1000]:
            # booti can move the Image to the placement requested by its header.
            offset, = struct.unpack_from("<Q", linux, 8)
            head = dump(qmp, LINUX_DESTINATION + offset, 0x1000, memory)
        if head != linux[:0x1000]:
            raise RuntimeError("Loaded Linux Image header did not match the NAND kernel")
        accesses = len(SD_EVENT.findall(trace.read_text(errors="replace")))
        if accesses:
            raise RuntimeError(f"Observed {accesses} SD controller or card events during stock boot")
        message = (f"{output.name}: original U-Boot decompressed the NAND kernel and entered Linux at {pc:#x}; "
                   "no SD commands or block reads")
        (output / "result.txt").write_text(message + "\n")
        print(message, flush=True)

    run(qemu, env, work, log_path, check)


def loader1_micon_body(snapshot):
    data = snapshot.read_bytes()
    if len(data) < 0x98 or data[:len(RESET_VECTOR)] != RESET_VECTOR:
        raise ValueError("Expected an S5M2 Loader1 SRAM capture starting at 0x08400000")
    replies = []
    for record, size in ((0x48, 3), (0x58, 23), (0x68, 3), (0x78, 3), (0x88, 3)):
        if data[record] != 1:
            raise ValueError(f"Missing cached Loader1 Micon record at {record:#x}")
        pointer, = struct.unpack_from("<Q", data, record + 8)
        offset = pointer - 0x08400000
        if not 0x98 <= offset <= len(data) - size:
            raise ValueError("A Loader1 Micon result falls outside the SRAM capture")
        replies.append(data[offset:offset + size])
    return b"".join(replies)


class Loader1Debugger:
    """Read-only execution probes over QEMU's local GDB remote connection."""

    def __init__(self, stream):
        self.stream = stream

    def cmd(self, command):
        payload = command.encode("ascii")
        checksum = sum(payload) & 0xff
        self.stream.write(b"$" + payload + f"#{checksum:02x}".encode("ascii"))
        self.stream.flush()
        if self.stream.read(2) != b"+$":
            raise RuntimeError(f"QEMU did not acknowledge GDB command {command}")
        reply = bytearray()
        while (byte := self.stream.read(1)) != b"#":
            if not byte:
                raise ConnectionError("QEMU disconnected during a GDB reply")
            reply.extend(byte)
        expected = f"{sum(reply) & 0xff:02x}".encode("ascii")
        if self.stream.read(2).lower() != expected:
            raise RuntimeError(f"Invalid GDB reply checksum for {command}")
        self.stream.write(b"+")
        self.stream.flush()
        return reply.decode("ascii")

    def hit(self, address):
        if self.cmd(f"Z1,{address:x},4") != "OK":
            raise RuntimeError("QEMU rejected an execution breakpoint")
        reply = self.cmd("vCont;c")
        # In QEMU's AArch64 register packet, PC follows x0..x30 and SP.
        registers = bytes.fromhex(self.cmd("g"))
        if not reply.startswith("T05") or int.from_bytes(registers[256:264], "little") != address:
            raise RuntimeError(f"Expected execution at {address:#x}, got {reply}")
        if self.cmd(f"z1,{address:x},4") != "OK":
            raise RuntimeError("QEMU failed to remove an execution breakpoint")
        return reply


def check_handoff(qmp, work, output, timeout):
    # Hardware execution breakpoints observe the handoff without changing guest memory.
    base, base_size = 0x40f926000, 0x1a5200
    app, app_size = 0x42d0e0000, 0xe176ad
    memory = work / "compare-memory"
    for address, size in ((base, base_size), (app, app_size)):
        if any(dump(qmp, address, size, memory)):
            raise RuntimeError(f"A boot component was present at {address:#x} before Loader1")
    with ExitStack() as stack:
        sock = stack.enter_context(socket.socket(socket.AF_UNIX, socket.SOCK_STREAM))
        sock.settimeout(max(10, timeout))
        sock.connect(str(work / "gdb"))
        debug = Loader1Debugger(stack.enter_context(sock.makefile("rwb")))
        debug.cmd("qSupported")
        if debug.cmd("Hc-1") != "OK":
            raise RuntimeError("QEMU could not resume all cores under observation")
        release = debug.hit(0x08201e38)
        for address, size, expected in (
            (base, base_size, "af6889c46fa6000748c09919c64e022d54fb1adf5f8ff33d40a722c500378601"),
            (app, app_size, "674d5c8fe928b413655d4014e9f62bd4fdaa32c8dc6746c7ffa5c6c1b2a2c622"),
        ):
            actual = sha256(dump(qmp, address, size, memory)).hexdigest()
            if actual != expected:
                raise RuntimeError(f"Stock component at {address:#x} differed: {actual}")
        if struct.unpack("<Q", dump(qmp, 0x08400200, 8, memory))[0] != base:
            raise RuntimeError("Loader1 did not publish the RTOS entry")
        entry = debug.hit(base)
        task = debug.hit(0x11d161060)
        expanded = dump(qmp, 0x41ca36000, 0x225c580, memory)
        expanded_hash = sha256(expanded).hexdigest()
        if expanded_hash != "ab9e862d6f1010f7d9b77c94a2aee02a0f0445816ac7a7afb9f9eb57ef203ceb":
            raise RuntimeError(f"The guest's expanded RTOS application differed: {expanded_hash}")
        if dump(qmp, 0x0840fff0, 4, memory) != struct.pack("<I", 0xbeefcafe):
            raise RuntimeError("The primary RTOS core did not publish its handshake")
        (output / "handoff.txt").write_text(
            f"release PC 0x08201e38 {release}\n"
            f"stock base and compressed application matched before release\n"
            f"stock RTOS entry PC {base:#x} {entry}\n"
            f"stock application startup task 0x11d161060 {task}\n"
            f"guest expanded 0x225c580 bytes with SHA-256 {expanded_hash}\n"
            "guest RTOS published 0xbeefcafe at 0x0840fff0\n")


def check_stock_ui(qmp, output, *, menu, playback):
    spec = spec_from_file_location("camera_ui", Path(__file__).with_name("camera-ui.py"))
    ui = module_from_spec(spec)
    spec.loader.exec_module(ui)
    camera = ui.Camera(None, output, 35)
    camera.command = qmp
    ui.complete_first_setup(camera, 120)
    if playback:
        camera.wait("Camera services ready", lambda: camera.words(0x4150CD510, 1),
                    lambda words: words == [5], seconds=90)
        camera.tap("backspace", .075)
        camera.wait("Firmware entered playback", camera.osd,
                    lambda words: words[2] == 0x3001, seconds=90)
        camera.screen("stock-card-playback", ui.photo_playing, seconds=90)
        if menu:
            camera.tap("backspace", .075)
            camera.wait("Returned to standby", camera.osd,
                        lambda words: words[2] == 0x1001, seconds=90)
    if menu:
        camera.screen("stock-menu", ui.menu_visible, "ret", attempts=3)


def verify_loader1(args, work, output):
    part = args.loader1.read_bytes()
    if sha256(part).hexdigest() != LOADER1_SHA256:
        raise ValueError("Expected the original S5M2 V3.7 loader1 partition")
    body = work / "loader1.bin"
    body.write_bytes(part[2048:])
    qemu, env = command(args, work, [(body, 0x08200000)], card=args.card, map_sram=True)
    env.update(S5M2_NAND_RAW=str(args.nand.resolve()), S5M2_NAND_CMD="1")
    if args.loader1_control:
        env.update(S5M2_LOADER1_CONTROL="1", S5M2_NAND_TRACE="1", S5M2_NAND_TRACE_MAX="9000")
    if args.loader1_ddr:
        env.update(S5M2_LOADER1_DDR="1", S5M2_DISP="1", S5M2_GPU_VG="gc355",
                   S5M2_I2C="1", S5M2_KEYS="1", S5M2_BIS_SPI="1", S5M2_SENSOR_SYNC="1")
    if args.micon_sram:
        profile = work / "micon.bin"
        profile.write_bytes(loader1_micon_body(args.micon_sram))
        env.update(S5M2_MICON="1", S5M2_LOADER1_MICON=str(profile))
    if args.micon_status is not None:
        env["S5M2_LOADER1_MICON_STATUS"] = args.micon_status
        (output / "micon-status.txt").write_text(f"User-modeled command 4e status: {args.micon_status}\n")
    if args.require_handoff:
        qemu += ["-gdb", f"unix:{work / 'gdb'},server=on,wait=off"]
    trace = output / "instructions.trace"
    qemu += ["-d", "in_asm,unimp", "-dfilter", f"0x08200000+{body.stat().st_size:#x},0x08400000+0x10,0x40f926000+0x180000,0x400180000+0x80000",
             "-D", trace]
    if args.playback:
        qemu += ["-trace", "enable=sdcard_read_block"]
    memory = work / "memory"
    vector = 0x08400000

    def check(qmp):
        if dump(qmp, vector, len(RESET_VECTOR), memory) != bytes(len(RESET_VECTOR)):
            raise RuntimeError("The vector was populated before loader1 ran")
        if args.require_handoff:
            check_handoff(qmp, work, output, args.loader1_seconds)
        qmp("cont")
        deadline = time.monotonic() + 4
        while time.monotonic() < deadline:
            if dump(qmp, vector, len(RESET_VECTOR), memory) == RESET_VECTOR:
                break
            time.sleep(0.04)
        else:
            raise RuntimeError("Stock loader1 did not install the expected SRAM vector")
        if args.menu or args.playback:
            check_stock_ui(qmp, output, menu=args.menu, playback=args.playback)
        else:
            time.sleep(args.loader1_seconds)
        qmp("stop")
        qmp("screendump", filename=str(output / "lcd.ppm"))
        for cpu in qmp("query-cpus-fast"):
            index = cpu["cpu-index"]
            text = qmp("human-monitor-command", **{"command-line": "info registers", "cpu-index": index})
            (output / f"cpu{index}.txt").write_text(text)
        pc = registers(qmp, output / "registers.txt")
        (output / "vector.bin").write_bytes(dump(qmp, vector, len(RESET_VECTOR), memory))
        if args.loader1_control:
            for name, address, size in (
                ("loader1-state", 0x08400000, 0x5000),
                ("loader1-stack", 0x0840c000, 0x2000),
                ("ddr-table-source", 0x0821c000, 0x2600),
            ):
                (output / f"{name}.bin").write_bytes(dump(qmp, address, size, memory))
            lines = trace.read_text(errors="replace")
            if not re.search(r"^0x0820186c:", lines, re.M):
                raise RuntimeError(f"Loader1 did not leave its first hardware poll. PC={pc:#x}")
        state = "; first hardware poll exited" if args.loader1_control else ""
        if args.require_handoff:
            state = "; RTOS handoff and decompressed application startup verified"
        if (args.menu or args.playback) and START_KERNEL not in (output / "uart.log").read_bytes():
            raise RuntimeError("Camera UI appeared without a stock U-Boot kernel handoff")
        if args.playback:
            if not re.search(r"^sdcard_read_block ", lines, re.M):
                raise RuntimeError("No SD card block reads during Loader1 playback")
            state += "; fixture photo read from slot 1 and verified on LCD"
        if args.menu:
            state += "; stock LCD menu verified"
        if pc == 0x0820209c:
            state += "; firmware reached its shutdown loop"
        message = f"loader1: stock code installed the vector at {vector:#x}{state}; last sampled PC {pc:#x}"
        (output / "result.txt").write_text(message + "\n")
        print(message, flush=True)

    run(qemu, env, work, output / "uart.log", check, observe=args.observe)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--nand", type=Path, default=ROOT / "work/nand/v37-rebuilt.raw")
    parser.add_argument("--loader1", type=Path, help="optional original V3.7 loader1 partition")
    parser.add_argument("--loader1-only", action="store_true", help="only execute Loader1")
    parser.add_argument("--loader1-control", action="store_true", help="enable and check inferred startup control")
    parser.add_argument("--micon-status", help="three modeled boot-status bytes for Micon command 4e, in hex")
    parser.add_argument("--micon-sram", type=Path, help="local capture of 0x08400000 with the cached Loader1 Micon data")
    parser.add_argument("--menu", action="store_true", help="operate the first-boot dialogs and verify the native menu")
    parser.add_argument("--playback", action="store_true", help="verify playback of the bundled slot 1 test photo on the stock LCD")
    parser.add_argument("--observe", action="store_true", help="leave the native QEMU window open after observation")
    parser.add_argument("--require-handoff", action="store_true", help="verify both guest-loaded images and break on the stock RTOS entry")
    parser.add_argument("--loader1-ddr", action="store_true", help="enable the functional V3.7 two-channel DDR PHY")
    parser.add_argument("--loader1-seconds", type=float, default=1.0, help="observe after Loader1 writes its vector")
    media = parser.add_mutually_exclusive_group()
    media.add_argument("--card", type=Path, help="override the slot 1 SD image")
    media.add_argument("--no-card", action="store_true", help="boot with both SD slots empty")
    parser.add_argument("--qemu", type=Path, default=DEFAULT_QEMU)
    parser.add_argument("--output-dir", type=Path, default=ROOT / "work/stock-fidelity")
    args = parser.parse_args()
    if (args.loader1_only or args.loader1_control or args.micon_sram) and not args.loader1:
        parser.error("Loader1-specific options require --loader1")
    if args.observe and not args.loader1_only:
        parser.error("--observe requires --loader1-only")
    if (args.menu or args.playback) and not (args.require_handoff and args.loader1_only):
        parser.error("stock UI checks require --require-handoff and --loader1-only")
    if args.playback and args.no_card:
        parser.error("--playback requires the slot 1 test photo")
    if args.micon_status is not None and (not args.micon_sram or not re.fullmatch("[a-fA-F0-9]{6}", args.micon_status)):
        parser.error("--micon-status requires six hex digits and --micon-sram")
    if args.require_handoff and not args.loader1_ddr:
        parser.error("--require-handoff requires --loader1-ddr")
    if args.loader1_ddr and not (args.loader1_control and args.micon_sram):
        parser.error("--loader1-ddr requires --loader1-control and --micon-sram")
    if args.loader1_seconds <= 0:
        parser.error("--loader1-seconds must be positive")
    args.output_dir.mkdir(parents=True, exist_ok=True)
    output = Path(tempfile.mkdtemp(prefix="run-", dir=args.output_dir.resolve()))
    print(f"Evidence: {output}", flush=True)
    with tempfile.TemporaryDirectory(prefix="s5-stock-", dir="/tmp") as tmp:
        work = Path(tmp)
        if not args.loader1_only:
            loads, linux = extract(args.nand, work)
            card = args.card
            if card is None and not args.no_card:
                card = work / "slot1.raw"
                subprocess.run([sys.executable, TOOLS / "make-sd-card.py", card], check=True)
            cases = [("no-card", None)]
            if card is not None:
                cases.append(("sd-inserted", card))
            for label, media in cases:
                evidence = output / label
                evidence.mkdir()
                verify_uboot(args, work, evidence, loads, linux, media)
        if args.loader1:
            if args.card is None and not args.no_card:
                args.card = Path(subprocess.check_output(
                    [sys.executable, TOOLS / "make-sd-card.py", "--ensure-default"], text=True).strip())
            evidence = output / "loader1"
            evidence.mkdir()
            verify_loader1(args, work, evidence)


if __name__ == "__main__":
    main()
