"""Start a paused S5M2 and access the board over QTest and QMP."""

from contextlib import ExitStack, contextmanager
import json
import os
from pathlib import Path
import socket
import subprocess
import time


DEFAULT_QEMU = Path(__file__).resolve().parents[2] / 'work/qemu-s5m2/build/qemu-system-aarch64'


def connect(path, process, stack):
    sock = stack.enter_context(socket.socket(socket.AF_UNIX))
    sock.settimeout(10)
    deadline = time.monotonic() + 10
    while True:
        if process.poll() is not None:
            raise RuntimeError(f'QEMU exited with status {process.returncode}')
        try:
            sock.connect(str(path))
            return stack.enter_context(sock.makefile('rwb', buffering=0))
        except (FileNotFoundError, ConnectionRefusedError):
            if time.monotonic() >= deadline:
                raise TimeoutError(f'Timed out connecting to {path.name}') from None
            time.sleep(.05)


def clients(monitor, qtest):
    def qmp(command, **arguments):
        monitor.write(json.dumps({'execute': command, 'arguments': arguments}).encode() + b'\n')
        while line := monitor.readline():
            reply = json.loads(line)
            if 'error' in reply:
                raise RuntimeError(f'{command}: {reply["error"]}')
            if 'return' in reply:
                return reply['return']
        raise ConnectionError('QMP disconnected')

    def q(command):
        qtest.write(command.encode() + b'\n')
        reply = qtest.readline().decode().split()
        if reply[:1] != ['OK']:
            raise RuntimeError(f'{command}: unexpected QTest reply {reply!r}')
        if len(reply) == 2:
            return int(reply[1], 0)

    if 'QMP' not in json.loads(monitor.readline()):
        raise RuntimeError('Expected a QMP greeting')
    qmp('qmp_capabilities')
    return q, qmp


@contextmanager
def machine(executable, directory, extra_env=None, *, ram_size="512M"):
    # A single literal in a valid raw LZ4 block selects the camera peripheral path.
    # The qtest accelerator never executes guest instructions.
    block = directory / 'payload.lz4'
    block.write_bytes(b'\x10\x00')
    env = {key: value for key, value in os.environ.items() if not key.startswith('S5M2_')}
    env.update(S5M2_RTOS='', S5M2_RTOS_LZ4=str(block))
    if extra_env:
        env.update(extra_env)
    args = [str(executable), '-M', 's5m2', '-m', ram_size, '-accel', 'qtest', '-S',
            '-display', 'none', '-monitor', 'none', '-serial', 'none',
            '-qmp', 'unix:qmp.sock,server=on,wait=off',
            '-qtest', 'unix:qtest.sock,server=on,wait=off', '-qtest-log', os.devnull]
    with (directory / 'qemu.log').open('w+') as log:
        process = subprocess.Popen(args, env=env, cwd=directory, stdin=subprocess.DEVNULL,
                                   stdout=log, stderr=log)
        try:
            with ExitStack() as stack:
                monitor = connect(directory / 'qmp.sock', process, stack)
                qtest = connect(directory / 'qtest.sock', process, stack)
                yield clients(monitor, qtest)
        except (OSError, RuntimeError, ValueError, AssertionError) as error:
            log.seek(0)
            raise RuntimeError(f'{error}\n{log.read()}') from error
        finally:
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
