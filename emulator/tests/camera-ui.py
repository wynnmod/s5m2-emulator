#!/usr/bin/env python3
"""Cold-boot the stock English S5M2 V3.7 LCD, change exposure and play a photo.

    python3 emulator/tests/camera-ui.py [--nand-raw path/to/v37.raw]

Uses the normal camera launcher, a private SD image and generated RGB preview bars.
Saves the firmware console log and LCD evidence under --output-dir.
"""

import argparse
import json
import os
from pathlib import Path
import re
import shutil
import socket
import subprocess
import sys
import tempfile
import time


REPO = Path(__file__).resolve().parents[2]
WIDTH, HEIGHT = 960, 640
BARS = [bytes.fromhex(color) for color in (
    'e0e0e0', 'dddd34', '30d6d6', '31d735', 'd836da', 'd73636', '2f32d7', '272727')]
CYAN = bytes.fromhex('16b3ff')
# Sky, sun, red mountain, snow and green mountain in the 2400x1600 A17 JPEG,
# sampled at the corresponding locations on the 960x640 display.
PHOTO_SAMPLES = {
    (30, 250): (23, 58, 80), (240, 200): (255, 175, 62),
    (245, 400): (126, 49, 29), (615, 220): (243, 241, 218),
    (614, 455): (41, 151, 138),
}


class Camera:
    def __init__(self, stream, output, step_timeout):
        self.stream = stream
        self.output = output
        self.frame_path = output / 'current.ppm'
        self.step_timeout = step_timeout

    def command(self, name, **arguments):
        self.stream.write(json.dumps({'execute': name, 'arguments': arguments}).encode() + b'\n')
        while line := self.stream.readline():
            reply = json.loads(line)
            if 'return' in reply:
                return reply['return']
            if 'error' in reply:
                raise RuntimeError(f"{name}: {reply['error']}")
        raise ConnectionError('QEMU closed QMP')

    def words(self, address, count):
        raw = self.command('human-monitor-command', **{'command-line': f'xp /{count}wx {address:#x}'})
        values = [int(number, 16) for number in re.findall(r'0x[0-9a-fA-F]+', raw)]
        if len(values) != count:
            raise RuntimeError(f'Unexpected memory response: {raw!r}')
        return values

    def osd(self):
        return self.words(0x4212D9F30, 8)

    def tap(self, key, duration):
        debounced = {'ret': 0x2000, 'mouse-left': 0x2000,
                     'right': 0x20, 'down': 0x10, 'backspace': 0x400000}.get(key)

        def wait_key_state(pressed):
            until = time.monotonic() + 2
            while time.monotonic() < until:
                if bool(self.words(0x416D240F0, 1)[0] & debounced) == pressed:
                    break
                time.sleep(.04)

        if debounced:
            wait_key_state(False)
        for down in (True, False):
            if key.startswith(('wheel-', 'mouse-')):
                button = key.removeprefix('mouse-')
                event = {'type': 'btn', 'data': {'button': button, 'down': down}}
            else:
                event = {'type': 'key', 'data': {'key': {'type': 'qcode', 'data': key}, 'down': down}}
            self.command('input-send-event', events=[event])
            if down:
                # Release once V3.7's key scanner has sampled the actual input.
                if debounced:
                    wait_key_state(True)
                else:
                    time.sleep(duration)

    def lcd(self):
        self.command('screendump', filename=str(self.frame_path), format='ppm')
        header, dimensions, depth, data = self.frame_path.read_bytes().split(b'\n', 3)
        if header != b'P6' or depth != b'255':
            raise RuntimeError('Expected an RGB8 PPM from QEMU')
        if dimensions != b'960 640' or len(data) != WIDTH * HEIGHT * 3:
            return b''   # The power-on QEMU surface is initially 800x600.
        return data

    def wait(self, label, read, matches, key=None, seconds=None, attempts=2):
        for attempt in range(attempts if key else 1):
            if key:
                self.tap(key, .35 if attempt and key == 'spc' else .075)
            end = time.monotonic() + (seconds or self.step_timeout)
            while time.monotonic() < end:
                current = read()
                if matches(current):
                    print(f'  {label}', flush=True)
                    return current
                time.sleep(.5)
        self.lcd()
        raise RuntimeError(f'{label} timed out; OSD {self.osd()}, app {self.words(0x415D9B100, 1)[0]:#x}')

    def screen(self, label, matches, key=None, attempts=2, seconds=None):
        frame = self.wait(label, self.lcd, lambda data: data and matches(data), key,
                          seconds=seconds, attempts=attempts)
        shutil.copyfile(self.frame_path, self.output / f'{label}.ppm')
        return frame


def pixel(frame, x, y):
    offset = 3 * (WIDTH * y + x)
    return frame[offset:offset + 3]


def standby_mode(frame):
    if any(pixel(frame, 120 * i + 60, 320) != color for i, color in enumerate(BARS)):
        return None
    # Sample the P's top-left stem and the A's crossbar and right leg, beside
    # the native movie-camera icon. Plain bars and other menu states lack them.
    strokes = tuple(pixel(frame, x, y) == b'\xdc\xdc\xdc'
                    for x, y in ((162, 605), (167, 624), (173, 631)))
    return {(True, False, False): 'P', (False, True, True): 'A'}.get(strokes)


def photo_playing(frame):
    for (x, y), expected in PHOTO_SAMPLES.items():
        if any(abs(actual - wanted) > 2 for actual, wanted in zip(pixel(frame, x, y), expected)):
            return False
    # The stock green playback triangle and the dark stroke of the 1/1 counter
    # overlay the pale banner in the JPEG.
    return pixel(frame, 46, 25) == b'\x00\xb4\x00' and max(pixel(frame, 910, 25)) < 6


def row_focused(frame):
    return pixel(frame, 240, 105) == CYAN and pixel(frame, 800, 115) == CYAN


def menu_visible(frame):
    # The camera can focus the category, page or setting when opening the menu.
    category = pixel(frame, 20, 124) in (bytes.fromhex('16afff'), CYAN)
    page = pixel(frame, 135, 10) == CYAN and pixel(frame, 320, 55) == bytes.fromhex('16afff')
    return category or page or row_focused(frame)


def choice_focused(frame, y):
    return pixel(frame, 650, y) == CYAN and not row_focused(frame)


def value_glyph(frame):
    # Compare P and A under the same row highlight, without depending on the rest of the LCD.
    return tuple(max(pixel(frame, x, y)) < 32 for y in range(80, 130) for x in range(850, 920))


def complete_first_setup(camera, boot_timeout):
    def osd_page(label, message, page, key='ret', seconds=None):
        return camera.wait(label, camera.osd, lambda words: words[1:3] == [message, page], key, seconds)

    osd_page('Initial time-zone prompt', 0x23c, 0x1001, None, boot_timeout)
    camera.screen('00-time-zone-prompt', lambda data:
                  pixel(data, 300, 262) == pixel(data, 700, 377) == b'\xdc\xdc\xdc')
    # The LCD prompt appears before the first Micon scan releases MENU/SET.
    # A press during that interval has no transition for the guest to observe.
    camera.wait('Startup MENU/SET released', lambda: camera.words(0x416D240F0, 1),
                lambda words: not (words[0] & 0x2000), seconds=boot_timeout)
    osd_page('Time-zone editor', 0, 0x5a)
    # The translucent DST toggle sits over the opaque gray map background.
    camera.screen('00a-time-zone-blend', lambda data:
                  pixel(data, 705, 480) == b'\x61' * 3 and
                  pixel(data, 730, 480) == b'\x0f' * 3)
    osd_page('Clock prompt', 0xe, 0x5a)
    osd_page('Clock editor', 0, 2)
    camera.screen('00b-clock-editor', lambda frame:
                  pixel(frame, 38, 31) == b'\xff\x8c\x46' and pixel(frame, 85, 165) == CYAN)
    camera.wait('Clock editor MENU/SET released', lambda: camera.words(0x416D240F0, 1),
                lambda words: not (words[0] & 0x2000))
    clock = camera.osd()[5]
    camera.wait('Wheel adjusted the clock', camera.osd,
                lambda words: words[1:3] == [0, 2] and words[5] != clock, 'wheel-up')
    osd_page('Clock saved', 0x9c, 2)
    result = camera.wait('Clock confirmation dismissed', camera.osd,
                         lambda words: words[1:3] in ([0, 0x1173], [0, 0x1001]), 'ret')
    if result[2] == 0x1173:
        osd_page('Lens prompt dismissed', 0, 0x1001)


def exercise(camera, boot_timeout, check_tdnr):
    complete_first_setup(camera, boot_timeout)
    camera.screen('01-standby-P', lambda frame: standby_mode(frame) == 'P')
    camera.screen('02-open-menu', menu_visible, 'ret')
    if not row_focused(camera.lcd()):
        # The first right press can move focus from the category column to the page column.
        camera.screen('03-exposure-row-P', row_focused, 'right', attempts=3)
    focused = camera.lcd()
    camera.screen('04-P-selected', lambda data: choice_focused(data, 105), 'right')
    camera.screen('04a-mouse-back', row_focused, 'mouse-right')
    camera.screen('04b-mouse-select', lambda data: choice_focused(data, 105), 'mouse-left')
    camera.screen('05-A-selected', lambda data: choice_focused(data, 175), 'down')
    saved = camera.screen('06-exposure-row-A', row_focused, 'ret')
    if sum(a != b for a, b in zip(value_glyph(saved), value_glyph(focused))) < 60:
        raise RuntimeError('The exposure value drawn on the menu row did not change')
    camera.screen('07-half-press-standby-A', lambda frame: standby_mode(frame) == 'A', 'spc')
    camera.screen('08-reopened-menu', menu_visible, 'ret')
    # The camera can remember the focused row. Return steps back through the menu layers.
    camera.screen('09-back-standby-A', lambda frame: standby_mode(frame) == 'A', 'esc', attempts=4)
    if camera.words(0x415D9B100, 1) != [0x5ac]:
        raise RuntimeError('Firmware did not return to the normal camera application state')

    # Backspace toggles both ways. A second press during a slow transition can
    # take the camera back before the first picture reaches the LCD.
    playback_timeout = max(90, camera.step_timeout)
    for label, page, matches in (
        ('10-playback-A17', 0x3001, photo_playing),
        ('11-back-from-playback-A', 0x1001, lambda frame: standby_mode(frame) == 'A'),
    ):
        # GPIO 103 is active low. The RTOS debounces it into bit 22.
        camera.wait('Playback button released',
                    lambda: camera.words(0x0D15101C, 1)[0] & 0x80
                    and not (camera.words(0x416D240F0, 1)[0] & 0x400000),
                    bool, seconds=playback_timeout)
        camera.tap('backspace', .075)
        camera.wait(f'Firmware entered page {page:#x}', camera.osd,
                    lambda words: words[2] == page, seconds=playback_timeout)
        camera.screen(label, matches, seconds=playback_timeout)

    if check_tdnr:
        camera.tap('1', .15)
        camera.tap('p', .15)
        # The V3.7 P single-shot path requests TDNR pipe 0. Its own callback
        # updates the received mask; an IRQ routed to pipe 1 cannot satisfy it.
        camera.wait('Original IEFW received the required TDNR pipe 0 callback',
                    lambda: camera.words(0x417CD5140, 3),
                    lambda words: words[0] & words[2] & 1,
                    seconds=max(90, camera.step_timeout))


def run_test(args, output, directory):
    qmp_path = directory / 'qmp.sock'
    card = directory / 'slot1.raw'
    subprocess.run([sys.executable, str(REPO / 'emulator/tools/make-sd-card.py'),
                    '--photo', str(Path(__file__).resolve().parent / 'fixtures/P1000001.JPG'),
                    str(card)], check=True)
    preview = output / 'bars.rgb'
    preview.write_bytes(b''.join(color * (WIDTH // len(BARS)) for color in BARS) * HEIGHT)
    command = [str(REPO / 'emulator/run.sh'), '--camera-ui', '--display', 'none',
               '--nand-raw', str(args.nand_raw.resolve()), '--preview-rgb', str(preview),
               '--sd-image', str(card),
               '--qemu-args', '-monitor', 'none', '-qmp', f'unix:{qmp_path},server=on,wait=off']
    env = dict(os.environ, S5M2_TIMEOUT='0', S5M2_LOG=str(output / 'uart.log'))
    if args.check_tdnr:
        # Transport fixtures only. This test observes the stock callback and UI.
        for width, height, pitch in ((3004, 1688, 2304), (1284, 860, 1280), (1284, 724, 1280)):
            length = height * pitch
            frame = directory / f'{width}x{height}-p{pitch}.imcomp'
            frame.write_bytes(b'Y' * length + b'C' * length)
        env.update(S5M2_ISP_EXPERIMENTAL='1', S5M2_TDNR_FRAMES=str(directory),
                   S5M2_FW_TRACE='isp')
    with (output / 'qemu.log').open('wb') as log:
        process = subprocess.Popen(command, cwd=REPO, env=env, stdin=subprocess.DEVNULL,
                                   stdout=log, stderr=subprocess.STDOUT)
        try:
            with socket.socket(socket.AF_UNIX) as sock:
                sock.settimeout(20)
                deadline = time.monotonic() + args.boot_timeout
                while True:
                    if process.poll() is not None:
                        raise RuntimeError(f'QEMU exited with status {process.returncode}')
                    try:
                        sock.connect(str(qmp_path))
                        break
                    except (FileNotFoundError, ConnectionRefusedError):
                        if time.monotonic() >= deadline:
                            raise TimeoutError('Timed out connecting to QMP')
                        time.sleep(.2)
                with sock.makefile('rwb', buffering=0) as stream:
                    if 'QMP' not in json.loads(stream.readline()):
                        raise ConnectionError('Expected a QMP greeting')
                    camera = Camera(stream, output, args.step_timeout)
                    camera.command('qmp_capabilities')
                    exercise(camera, args.boot_timeout, args.check_tdnr)
        finally:
            process.terminate()
            try:
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--nand-raw', type=Path, default=REPO / 'work/nand/v37-rebuilt.raw')
    parser.add_argument('--output-dir', type=Path, default=REPO / 'work/lcd-tests',
                        help='parent directory for per-run logs and LCD screenshots')
    parser.add_argument('--boot-timeout', type=int, default=300, metavar='SECONDS')
    parser.add_argument('--step-timeout', type=int, default=35, metavar='SECONDS')
    parser.add_argument('--check-tdnr', action='store_true',
                        help='also replay native-layout test bytes and check the V3.7 frame callback')
    args = parser.parse_args()
    if args.nand_raw == REPO / 'work/nand/v37-rebuilt.raw' and not args.nand_raw.is_file():
        subprocess.run([sys.executable, REPO / 'emulator/tools/prepare-runtime.py'], check=True)
    if not args.nand_raw.is_file():
        parser.error(f'Missing V3.7 raw NAND image: {args.nand_raw}')
    if min(args.boot_timeout, args.step_timeout) <= 0:
        parser.error('Timeouts must be positive')
    args.output_dir.mkdir(parents=True, exist_ok=True)
    output = Path(tempfile.mkdtemp(dir=args.output_dir.resolve(), prefix='run-'))
    print(f'LCD regression artifacts: {output}', flush=True)
    try:
        with tempfile.TemporaryDirectory(dir='/tmp', prefix='s5m2-lcd-') as tmp:
            run_test(args, output, Path(tmp))
    except (OSError, ValueError, RuntimeError, subprocess.CalledProcessError) as exc:
        print(f'FAIL: {exc}. See {output}', file=sys.stderr)
        return 1
    print('PASS: cold boot, controls, exposure P to A, playback of the SD photo and return to standby.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
