#!/usr/bin/env python3
"""Verify Milbeaut GPIO write masks, cold-boot key/CD state, and SDHCI diagnostics."""

import argparse
from contextlib import ExitStack, contextmanager
import os
from pathlib import Path
import subprocess
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parent))
from s5m2_qtest import DEFAULT_QEMU, clients, connect, machine


@contextmanager
def qtest_board(qemu, directory, *, extra_env=None, extra_args=()):
    block = directory / 'payload.lz4'
    block.write_bytes(b'\x10\x00')
    env = {k: v for k, v in os.environ.items() if not k.startswith('S5M2_')}
    env.update(S5M2_RTOS='', S5M2_RTOS_LZ4=str(block))
    if extra_env:
        env.update(extra_env)
    args = [
        str(qemu), '-M', 's5m2', '-m', '512M', '-accel', 'qtest', '-S',
        '-display', 'none', '-monitor', 'none', '-serial', 'none',
        '-qmp', 'unix:qmp.sock,server=on,wait=off',
        '-qtest', 'unix:qtest.sock,server=on,wait=off', '-qtest-log', os.devnull,
        *extra_args,
    ]
    log_path = directory / 'qemu.log'
    with log_path.open('w+') as log:
        process = subprocess.Popen(
            args, env=env, cwd=directory,
            stdin=subprocess.DEVNULL, stdout=log, stderr=log,
        )
        try:
            with ExitStack() as stack:
                monitor = connect(directory / 'qmp.sock', process, stack)
                qtest = connect(directory / 'qtest.sock', process, stack)
                q, qmp = clients(monitor, qtest)
                yield q, qmp, log_path
                qmp('quit')
        except (OSError, RuntimeError, ValueError, AssertionError) as error:
            log.seek(0)
            raise RuntimeError(f'{error}\n{log.read()}') from error
        finally:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()


def test_milbeaut_masked_gpio(qemu):
    with tempfile.TemporaryDirectory() as temp:
        with machine(qemu, Path(temp)) as (q, qmp):
            # Test PDR/DDR/EPCR/PUDER/PUDCR upper-16-bit write masks across banks.
            for addr in (0x0d15101c, 0x0d15111c, 0x0d15121c, 0x0d15131c, 0x0d15141c):
                q(f'writel {addr:#x} 0x00040004')
                assert q(f'readl {addr:#x}') == 0x0004
                q(f'writel {addr:#x} 0x00020002')
                assert q(f'readl {addr:#x}') == 0x0006
                # Clearing bit 2 with mask=0x0004, data=0x0000 preserves bit 1.
                q(f'writel {addr:#x} 0x00040000')
                assert q(f'readl {addr:#x}') == 0x0002
                # Unmasked bit 0 write is ignored.
                q(f'writel {addr:#x} 0x00000001')
                assert q(f'readl {addr:#x}') == 0x0002

            # Bit 5 on 0x0D151030 is a latched output bit.
            q('writel 0x0d151030 0x00200020')
            assert (q('readl 0x0d151030') & 0x20) == 0x20
            q('writel 0x0d151030 0x00200000')
            assert (q('readl 0x0d151030') & 0x20) == 0

            # system_reset clears the 0x0D151000..0x0D1514FF GPIO banks.
            q('writel 0x0d151030 0x00200020')
            qmp('system_reset')
            for addr in (0x0d15101c, 0x0d15111c, 0x0d15121c, 0x0d15131c, 0x0d15141c):
                assert q(f'readl {addr:#x}') == 0
            assert (q('readl 0x0d151030') & 0x20) == 0


def test_cold_boot_keys_and_slot2_cd(qemu):
    for slot2 in (False, True):
        with tempfile.TemporaryDirectory() as temp:
            d = Path(temp)
            drives = []
            for idx in (0, 1) if slot2 else (0,):
                raw = d / f'sd{idx}.raw'
                with raw.open('wb') as f:
                    f.truncate(64 * 1024 * 1024)
                drives.extend(['-drive', f'if=sd,index={idx},file={raw},format=raw'])

            with qtest_board(qemu, d, extra_env={'S5M2_KEYS': '1'}, extra_args=drives) as (q, qmp, _):
                w1 = q('readl 0x0d15101c')
                w2 = q('readl 0x0d151030')
                # Cold boot before Loader1 table 0x0820D410:
                # w1 has bits 0 and 3 high; bits 1,2 are not yet driven high.
                assert (w1 & 0x0f) == 0x09, f'unexpected cold w1={w1:#x}'
                # Slot 1 CD (bit 0) is active-low inserted (0); bits 3,5 are low before 0x0820D410.
                assert (w2 & 0x01) == 0
                expected_w2_38 = 0x00 if slot2 else 0x10
                assert (w2 & 0x38) == expected_w2_38, f'unexpected cold w2={w2:#x}'

                # Simulate 0x0820D410 setting bits 3 and 5 high.
                q('writel 0x0d151030 0x0fff0028')
                w2_warm = q('readl 0x0d151030')
                expected_warm_38 = 0x28 if slot2 else 0x38
                assert (w2_warm & 0x38) == expected_warm_38, f'unexpected warm w2={w2_warm:#x}'


def test_sdhci_and_clock_diagnostics(qemu):
    with tempfile.TemporaryDirectory() as temp:
        d = Path(temp)
        raw = d / 'sd0.raw'
        with raw.open('wb') as f:
            f.truncate(64 * 1024 * 1024)
        extra = [
            '-d', 'guest_errors',
            '-drive', f'if=sd,index=0,file={raw},format=raw',
        ]
        with qtest_board(qemu, d, extra_args=extra) as (q, qmp, log_path):
            # Phase 1: Boot-ROM-compliant 32-bit sequence emits no SDHCI warnings.
            q('readl 0x19820024')            # PRNSTS
            q('writel 0x1982002c 0x0001')    # INT_CLK_EN
            clk = q('readl 0x1982002c')
            assert clk & 0x0002, f'INT_CLK_STABLE not set: {clk:#x}'
            q('writel 0x1982002c 0x0007')    # INT_CLK_EN | INT_CLK_STABLE | SD_CLK_EN
            log_text = log_path.read_text()
            assert 's5m2: sd1' not in log_text, f'unexpected warning in clean phase:\n{log_text}'

            # Phase 2: Reset clears state; non-compliant accesses emit non-fatal diagnostics.
            qmp('system_reset')
            q('writel 0x0d1520a0 0x1')
            q('writel 0x0d152000 0x2')
            q('writel 0x0d1501ac 0x3')
            q('writew 0x1982002c 0x0007')    # 16-bit write + CLKCON skip-stable + 0x0D15 dirty
            q('readw 0x19820030')            # 16-bit read
            q('writel 0x19820004 0x00010200')
            q('writel 0x19820008 0x00000000')
            q('writel 0x1982000c 0x113a0010')  # CMD17 without reading PRNSTS

            log_text = log_path.read_text()
            expected = (
                's5m2: sd1 accessed after 0x0D15xxxx clock/pinmux write '
                '(CLKSTOP1=0x1 CLKSEL1=0x2 PINMUX_01AC=0x3',
                's5m2: sd1 16-bit write at +0x2c',
                's5m2: sd1 CLKCON write 0x7 sets INT_CLK_EN+SD_CLK_EN without polling INT_CLK_STABLE',
                's5m2: sd1 16-bit read at +0x30',
                's5m2: sd1 CMD17 issued without reading PRNSTS inhibit bits',
            )
            for snippet in expected:
                assert snippet in log_text, f'missing {snippet!r} in:\n{log_text}'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--qemu', type=Path, default=DEFAULT_QEMU)
    args = parser.parse_args()
    test_milbeaut_masked_gpio(args.qemu)
    test_cold_boot_keys_and_slot2_cd(args.qemu)
    test_sdhci_and_clock_diagnostics(args.qemu)
    print('GPIO write-masks, cold-boot state, and SDHCI diagnostics OK')


if __name__ == '__main__':
    main()
