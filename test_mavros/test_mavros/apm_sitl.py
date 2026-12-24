#!/usr/bin/env python3
#
# mavros
# Copyright 2026 Vladimir Ermakov, All rights reserved.
#
# This file is part of the mavros package and subject to the license terms
# in the top-level LICENSE file of the mavros repository.
# https://github.com/mavlink/mavros/tree/master/LICENSE.md
#
"""
Fetch and run a pinned ArduPilot SITL binary.

The binaries are the ones ArduPilot publishes for each stable release. Each
file is pinned here by URL and SHA-256: a file with another digest is never
kept and never run.
"""

import argparse
import contextlib
import dataclasses
import hashlib
import os
import pathlib
import platform
import signal
import subprocess
import sys
import tempfile
import urllib.request


@dataclasses.dataclass(frozen=True)
class Pinned:
    """A file to download: where from, and what it must be."""

    name: str
    url: str
    sha256: str
    executable: bool = False


@dataclasses.dataclass(frozen=True)
class Vehicle:
    """A pinned autopilot build and how to start it."""

    version: str
    binary: Pinned
    defaults: Pinned
    model: str


_FIRMWARE = 'https://firmware.ardupilot.org'
_SOURCE = 'https://raw.githubusercontent.com/ArduPilot/ardupilot'

# To move to another release: change the version and the commit (it is in
# git-version.txt next to the binary), fetch both files, check where they come
# from, and put in the output of sha256sum.
VEHICLES = {
    'copter': Vehicle(
        version='4.7.3',
        binary=Pinned(
            name='arducopter',
            url=f'{_FIRMWARE}/Copter/stable-4.7.3/SITL_x86_64_linux_gnu/arducopter',
            sha256='37e8502e9dd7ed19f4e825c37e2992f4128d41f1cc92837c1dc07a172b62cb1e',
            executable=True,
        ),
        defaults=Pinned(
            name='copter.parm',
            url=(
                f'{_SOURCE}/d9c5097c3d8333435712ffed86bca8ce00c4bb46'
                '/Tools/autotest/default_params/copter.parm'
            ),
            sha256='5e01345b45d1c6190b28bece5638bbdd4cf1cce35e05bbbf480ab24d2b51aa0e',
        ),
        model='+',
    ),
}

#: Where the simulated vehicle starts: latitude, longitude, altitude AMSL, heading.
DEFAULT_HOME = '-35.363261,149.165230,584,353'
DEFAULT_PORT = 5760


class SitlError(RuntimeError):
    pass


def supported() -> bool:
    """Tell whether the published binaries run on this machine."""
    return sys.platform.startswith('linux') and platform.machine() in ('x86_64', 'AMD64')


def cache_dir() -> pathlib.Path:
    """Directory the downloads are kept in."""
    env = os.environ.get('MAVROS_SITL_CACHE')
    if env:
        return pathlib.Path(env)
    base = os.environ.get('XDG_CACHE_HOME') or os.path.join(os.path.expanduser('~'), '.cache')
    return pathlib.Path(base) / 'mavros' / 'apm_sitl'


def _sha256(path: pathlib.Path) -> str:
    digest = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            digest.update(chunk)
    return digest.hexdigest()


def _fetch_one(pin: Pinned, directory: pathlib.Path) -> pathlib.Path:
    target = directory / pin.name
    if target.exists():
        # checked every time: the cache is only a file somebody could change
        if _sha256(target) == pin.sha256:
            return target
        target.unlink()

    if not pin.url.startswith('https://'):
        raise SitlError(f'{pin.url}: only https downloads are allowed')

    directory.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(dir=directory, prefix=pin.name + '.')
    tmp = pathlib.Path(tmp_name)
    try:
        with os.fdopen(fd, 'wb') as out:
            request = urllib.request.Request(pin.url, headers={'User-Agent': 'mavros-test'})
            # The URL is one of the constants above, https only, and the content is
            # checked against its pinned digest below (dynamic-urllib-use-detected).
            with urllib.request.urlopen(request, timeout=60) as response:  # nosemgrep
                for chunk in iter(lambda: response.read(1 << 20), b''):
                    out.write(chunk)

        got = _sha256(tmp)
        if got != pin.sha256:
            raise SitlError(
                f'{pin.url}: SHA-256 is {got}, pinned is {pin.sha256}. The file is not kept.'
            )

        tmp.chmod(0o755 if pin.executable else 0o644)
        tmp.replace(target)
    finally:
        with contextlib.suppress(FileNotFoundError):
            tmp.unlink()

    return target


def fetch(vehicle: str = 'copter') -> tuple[pathlib.Path, pathlib.Path]:
    """Download the pinned binary and its default parameters, or take them from the cache."""
    if not supported():
        raise SitlError('ArduPilot publishes SITL binaries for Linux on x86_64 only')

    v = VEHICLES[vehicle]
    directory = cache_dir() / f'{vehicle}-{v.version}'
    return _fetch_one(v.binary, directory), _fetch_one(v.defaults, directory)


def command(
    vehicle: str = 'copter',
    *,
    home: str = DEFAULT_HOME,
    speedup: float = 1.0,
    port: int = DEFAULT_PORT,
) -> list[str]:
    """Command line of the simulator. It listens for MAVLink on TCP `port`."""
    binary, defaults = fetch(vehicle)
    return [
        str(binary),
        '--model', VEHICLES[vehicle].model,
        '--speedup', str(speedup),
        '--defaults', str(defaults),
        '--home', home,
        '--base-port', str(port),
        '--wipe',
    ]


@contextlib.contextmanager
def running(vehicle: str = 'copter', *, log=None, **kwargs):
    """
    Run the simulator for the time of the block.

    It runs in a new empty directory, where it keeps its parameter storage
    and logs, so every run starts from the default parameters. The directory
    is `workdir` of the yielded process; it is also what MAVLink FTP serves.
    """
    cmd = command(vehicle, **kwargs)
    with tempfile.TemporaryDirectory(prefix='apm_sitl.') as workdir:
        proc = subprocess.Popen(
            cmd,
            cwd=workdir,
            stdin=subprocess.DEVNULL,
            stdout=log if log is not None else subprocess.DEVNULL,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        proc.workdir = pathlib.Path(workdir)
        try:
            yield proc
        finally:
            stop(proc)


def stop(proc: subprocess.Popen, timeout: float = 5.0):
    """Stop a process started in its own session, with all it has started."""
    if proc.poll() is not None:
        return
    for sig in (signal.SIGINT, signal.SIGKILL):
        with contextlib.suppress(ProcessLookupError):
            os.killpg(proc.pid, sig)
        try:
            proc.wait(timeout)
            return
        except subprocess.TimeoutExpired:
            continue


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    parser.add_argument('action', choices=['fetch', 'run'], help='download only, or run')
    parser.add_argument('--vehicle', choices=sorted(VEHICLES), default='copter')
    parser.add_argument('--home', default=DEFAULT_HOME, help='lat,lon,alt,heading')
    parser.add_argument('--speedup', type=float, default=1.0)
    parser.add_argument('--port', type=int, default=DEFAULT_PORT, help='MAVLink TCP port')
    args = parser.parse_args(argv)

    try:
        if args.action == 'fetch':
            for path in fetch(args.vehicle):
                print(path)
            return 0

        print(f'fcu_url:=tcp://localhost:{args.port}', file=sys.stderr)
        with running(
            args.vehicle, log=sys.stdout, home=args.home, speedup=args.speedup, port=args.port
        ) as proc:
            try:
                return proc.wait()
            except KeyboardInterrupt:
                return 0
    except SitlError as ex:
        print(f'error: {ex}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
