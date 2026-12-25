#
# mavros
# Copyright 2026 Vladimir Ermakov, All rights reserved.
#
# This file is part of the mavros package and subject to the license terms
# in the top-level LICENSE file of the mavros repository.
# https://github.com/mavlink/mavros/tree/master/LICENSE.md
#
"""
MAVROS against a simulated ArduCopter: parameters, a mission, files, and a short flight.

Skipped unless MAVROS_TEST_SITL=1, because it downloads the pinned autopilot
binary. See README.md.
"""

import errno
import os
import pathlib
import struct
import subprocess
import sys
import time

from ament_index_python.packages import get_package_prefix
from mavros.nuttx_crc32 import nuttx_crc32
from mavros_msgs.msg import FileEntry, State, Waypoint
from mavros_msgs.srv import (
    CommandBool,
    CommandTOL,
    FileChecksum,
    FileClose,
    FileList,
    FileMakeDir,
    FileOpen,
    FileRead,
    FileRemove,
    FileRemoveDir,
    FileRename,
    FileWrite,
    ParamPull,
    SetMode,
    StreamRate,
    WaypointPull,
    WaypointPush,
)
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float64
from test_mavros import apm_sitl

pytestmark = [
    pytest.mark.skipif(
        os.environ.get('MAVROS_TEST_SITL') != '1',
        reason='set MAVROS_TEST_SITL=1 to run tests that download and fly ArduPilot SITL',
    ),
    pytest.mark.skipif(not apm_sitl.supported(), reason='no ArduPilot SITL binary for this host'),
]

#: The simulation runs faster than real time, the limits below are wall time.
SPEEDUP = float(os.environ.get('MAVROS_TEST_SITL_SPEEDUP', '5'))
TAKEOFF_ALT = 10.0


class Flight:
    """The simulator, a MAVROS node connected to it, and a client node."""

    def __init__(self, log_dir: pathlib.Path):
        # a ROS domain of our own: nothing else on the machine talks to this vehicle
        self.env = dict(os.environ, ROS_DOMAIN_ID=str(1 + os.getpid() % 100))
        self.sitl_log = open(log_dir / 'sitl.log', 'wb')
        self.mavros_log = open(log_dir / 'mavros.log', 'wb')

        self.sitl_cm = apm_sitl.running('copter', log=self.sitl_log, speedup=SPEEDUP)
        self.sitl = self.sitl_cm.__enter__()

        mavros_node = pathlib.Path(get_package_prefix('mavros')) / 'lib' / 'mavros' / 'mavros_node'
        self.mavros = subprocess.Popen(
            [
                str(mavros_node), '--ros-args',
                '-p', f'fcu_url:=tcp://localhost:{apm_sitl.DEFAULT_PORT}',
            ],
            env=self.env,
            stdin=subprocess.DEVNULL,
            stdout=self.mavros_log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )

        self.context = rclpy.Context()
        rclpy.init(context=self.context, domain_id=int(self.env['ROS_DOMAIN_ID']))
        self.node = rclpy.create_node('test_apm_copter', context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)

        self.state = State()
        self.rel_alt = None
        self.node.create_subscription(State, '/mavros/state', self._on_state, 10)
        self.node.create_subscription(
            Float64, '/mavros/global_position/rel_alt', self._on_rel_alt, qos_profile_sensor_data
        )

    def _on_state(self, msg):
        self.state = msg

    def _on_rel_alt(self, msg):
        self.rel_alt = msg.data

    def close(self):
        self.executor.shutdown()
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)
        apm_sitl.stop(self.mavros)
        self.sitl_cm.__exit__(None, None, None)
        self.sitl_log.close()
        self.mavros_log.close()

    def alive(self):
        assert self.sitl.poll() is None, 'the simulator has exited'
        assert self.mavros.poll() is None, 'mavros_node has exited'

    def wait(self, what, timeout):
        """Spin until what() is true. False when the time is out."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.alive()
            if what():
                return True
            self.executor.spin_once(timeout_sec=0.1)
        return bool(what())

    def call(self, srv_type, name, request, timeout=60.0):
        client = self.node.create_client(srv_type, name)
        try:
            assert self.wait(client.service_is_ready, 30.0), f'no service {name}'
            future = client.call_async(request)
            assert self.wait(future.done, timeout), f'no answer from {name}'
            return future.result()
        finally:
            self.node.destroy_client(client)


@pytest.fixture(scope='module')
def flight(tmp_path_factory):
    log_dir = tmp_path_factory.mktemp('apm_copter')
    f = Flight(log_dir)
    try:
        yield f
    finally:
        f.close()
        # the tail of both logs goes to the test report
        for name in ('sitl.log', 'mavros.log'):
            lines = (log_dir / name).read_text(errors='replace').splitlines()[-40:]
            print(f'--- {name}', *lines, sep='\n')


def test_connects(flight):
    assert flight.wait(lambda: flight.state.connected, 60.0), 'no HEARTBEAT from the autopilot'


def test_telemetry_streams(flight):
    # ArduPilot sends telemetry only at the rates the ground station asks for
    flight.call(
        StreamRate,
        '/mavros/set_stream_rate',
        StreamRate.Request(stream_id=StreamRate.Request.STREAM_ALL, message_rate=10, on_off=True),
    )

    assert flight.wait(lambda: flight.rel_alt is not None, 30.0), 'no GLOBAL_POSITION_INT'


def test_parameters_are_pulled(flight):
    res = flight.call(ParamPull, '/mavros/param/pull', ParamPull.Request(force_pull=True), 120.0)

    assert res.success
    # ArduCopter has over a thousand parameters; the exact number changes with releases
    assert res.param_received > 500


def _waypoint(command, lat=0.0, lon=0.0, alt=0.0, frame=Waypoint.FRAME_GLOBAL_REL_ALT):
    return Waypoint(
        frame=frame,
        command=command,
        is_current=False,
        autocontinue=True,
        x_lat=lat,
        y_long=lon,
        z_alt=alt,
    )


def test_mission_round_trip(flight):
    lat, lon = (float(v) for v in apm_sitl.DEFAULT_HOME.split(',')[:2])
    mission = [
        # ArduPilot keeps home in the first item
        _waypoint(16, lat, lon, 0.0, Waypoint.FRAME_GLOBAL),
        _waypoint(22, alt=TAKEOFF_ALT),
        _waypoint(16, lat + 0.0002, lon, TAKEOFF_ALT),
        _waypoint(20),
    ]

    req = WaypointPush.Request(start_index=0, waypoints=mission)
    res = flight.call(WaypointPush, '/mavros/mission/push', req)
    assert res.success
    assert res.wp_transfered == len(mission)

    res = flight.call(WaypointPull, '/mavros/mission/pull', WaypointPull.Request())
    assert res.success
    assert res.wp_received == len(mission)


#: Longer than one FTP packet (239 bytes of data), and the last packet is not full.
FTP_DATA = bytes(range(256)) * 20 + b'tail'


def _ftp(flight, srv_type, name, **request):
    return flight.call(srv_type, f'/mavros/ftp/{name}', srv_type.Request(**request))


def _ftp_list(flight, path):
    res = _ftp(flight, FileList, 'list', dir_path=str(path))
    assert res.success, os.strerror(res.r_errno)
    # ArduPilot lists the directory itself and its parent too
    names = [e.name for e in res.list if e.name not in ('.', '..')]
    assert len(names) == len(set(names)), f'listed twice: {names}'
    return {e.name: e for e in res.list if e.name in names}


def _ftp_write(flight, path, data, mode=FileOpen.Request.MODE_CREATE, chunk=1000):
    """Write a file in several requests, each takes several packets."""
    path = str(path)
    res = _ftp(flight, FileOpen, 'open', file_path=path, mode=mode)
    assert res.success, os.strerror(res.r_errno)
    try:
        for offset in range(0, len(data), chunk):
            res = _ftp(
                flight, FileWrite, 'write',
                file_path=path, offset=offset, data=data[offset:offset + chunk],
            )
            assert res.success, os.strerror(res.r_errno)
    finally:
        res = _ftp(flight, FileClose, 'close', file_path=path)
    assert res.success, os.strerror(res.r_errno)


def _ftp_read(flight, path, chunk=2000):
    """Read a file to its end. Gives the size open has reported, and the data."""
    path = str(path)
    res = _ftp(flight, FileOpen, 'open', file_path=path, mode=FileOpen.Request.MODE_READ)
    assert res.success, os.strerror(res.r_errno)
    size = res.size
    data = b''
    try:
        while True:
            res = _ftp(flight, FileRead, 'read', file_path=path, offset=len(data), size=chunk)
            assert res.success, os.strerror(res.r_errno)
            data += bytes(res.data)
            if len(res.data) < chunk:
                break
    finally:
        res = _ftp(flight, FileClose, 'close', file_path=path)
    assert res.success, os.strerror(res.r_errno)
    return size, data


class FtpDir:
    """A directory the autopilot serves: its path for the autopilot, and for us."""

    def __init__(self, flight, name):
        # The simulator serves its working directory as the root. It runs on
        # this machine, so the tests look there to see what the autopilot did.
        self.local = flight.sitl.workdir / name
        self.remote = pathlib.PurePosixPath('/') / name


@pytest.fixture
def ftp_dir(flight, request):
    """Give an empty directory the autopilot serves by MAVLink FTP."""
    d = FtpDir(flight, f'ftp_{request.node.name}')
    res = _ftp(flight, FileMakeDir, 'mkdir', dir_path=str(d.remote))
    assert res.success, os.strerror(res.r_errno)
    assert d.local.is_dir()
    return d


def test_ftp_list(flight, ftp_dir):
    (ftp_dir.local / 'file.bin').write_bytes(FTP_DATA)
    (ftp_dir.local / 'empty.txt').touch()
    (ftp_dir.local / 'sub').mkdir()

    entries = _ftp_list(flight, ftp_dir.remote)

    assert set(entries) == {'file.bin', 'empty.txt', 'sub'}
    assert entries['file.bin'].type == FileEntry.TYPE_FILE
    assert entries['file.bin'].size == len(FTP_DATA)
    assert entries['empty.txt'].size == 0
    assert entries['sub'].type == FileEntry.TYPE_DIRECTORY

    assert _ftp_list(flight, ftp_dir.remote / 'sub') == {}

    res = _ftp(flight, FileList, 'list', dir_path='/')
    assert res.success, os.strerror(res.r_errno)
    assert ftp_dir.local.name in [e.name for e in res.list]


def test_ftp_list_long_directory(flight, ftp_dir):
    # more names than one packet takes
    names = {f'file_with_a_long_name_{i:03d}.txt' for i in range(60)}
    for name in names:
        (ftp_dir.local / name).write_bytes(b'x' * 7)

    entries = _ftp_list(flight, ftp_dir.remote)

    assert set(entries) == names
    assert {e.size for e in entries.values()} == {7}


def test_ftp_list_missing_directory(flight, ftp_dir):
    res = _ftp(flight, FileList, 'list', dir_path=str(ftp_dir.remote / 'missing'))

    assert not res.success
    assert res.r_errno == errno.ENOENT


def test_ftp_write(flight, ftp_dir):
    _ftp_write(flight, ftp_dir.remote / 'file.bin', FTP_DATA)

    assert (ftp_dir.local / 'file.bin').read_bytes() == FTP_DATA


def test_ftp_write_to_existing_file(flight, ftp_dir):
    (ftp_dir.local / 'file.bin').write_bytes(FTP_DATA)
    new = b'new content'

    _ftp_write(flight, ftp_dir.remote / 'file.bin', new, FileOpen.Request.MODE_WRITE)

    # open for write does not truncate: what was after the new data stays
    assert (ftp_dir.local / 'file.bin').read_bytes() == new + FTP_DATA[len(new):]


def test_ftp_create_replaces_the_file(flight, ftp_dir):
    (ftp_dir.local / 'file.bin').write_bytes(FTP_DATA)
    new = b'new content'

    # ArduPilot does not refuse to create a file that exists, it empties it
    _ftp_write(flight, ftp_dir.remote / 'file.bin', new, FileOpen.Request.MODE_CREATE)

    assert (ftp_dir.local / 'file.bin').read_bytes() == new


def test_ftp_read(flight, ftp_dir):
    (ftp_dir.local / 'file.bin').write_bytes(FTP_DATA)

    size, data = _ftp_read(flight, ftp_dir.remote / 'file.bin')

    assert size == len(FTP_DATA)
    assert data == FTP_DATA


def test_ftp_read_at_offset(flight, ftp_dir):
    path = str(ftp_dir.remote / 'file.bin')
    (ftp_dir.local / 'file.bin').write_bytes(FTP_DATA)
    res = _ftp(flight, FileOpen, 'open', file_path=path, mode=FileOpen.Request.MODE_READ)
    assert res.success, os.strerror(res.r_errno)

    try:
        res = _ftp(flight, FileRead, 'read', file_path=path, offset=1000, size=500)
        assert res.success, os.strerror(res.r_errno)
        assert bytes(res.data) == FTP_DATA[1000:1500]

        # past the end: what is left
        res = _ftp(flight, FileRead, 'read', file_path=path, offset=len(FTP_DATA) - 4, size=500)
        assert res.success, os.strerror(res.r_errno)
        assert bytes(res.data) == b'tail'
    finally:
        res = _ftp(flight, FileClose, 'close', file_path=path)
    assert res.success, os.strerror(res.r_errno)


def test_ftp_write_and_read_back(flight, ftp_dir):
    _ftp_write(flight, ftp_dir.remote / 'file.bin', FTP_DATA)

    assert _ftp_read(flight, ftp_dir.remote / 'file.bin') == (len(FTP_DATA), FTP_DATA)


def test_ftp_open_missing_file(flight, ftp_dir):
    path = str(ftp_dir.remote / 'missing.bin')

    res = _ftp(flight, FileOpen, 'open', file_path=path, mode=FileOpen.Request.MODE_READ)

    assert not res.success
    assert res.r_errno == errno.ENOENT

    # it is not left open
    res = _ftp(flight, FileClose, 'close', file_path=path)
    assert not res.success
    assert res.r_errno == errno.EBADF


def test_ftp_file_is_opened_once(flight, ftp_dir):
    path = str(ftp_dir.remote / 'file.bin')
    (ftp_dir.local / 'file.bin').write_bytes(FTP_DATA)
    res = _ftp(flight, FileOpen, 'open', file_path=path, mode=FileOpen.Request.MODE_READ)
    assert res.success, os.strerror(res.r_errno)

    try:
        res = _ftp(flight, FileOpen, 'open', file_path=path, mode=FileOpen.Request.MODE_READ)
        assert not res.success
        assert res.r_errno == errno.EALREADY
    finally:
        res = _ftp(flight, FileClose, 'close', file_path=path)
    assert res.success, os.strerror(res.r_errno)

    # and can be opened again after close
    assert _ftp_read(flight, path) == (len(FTP_DATA), FTP_DATA)


def test_ftp_read_needs_open(flight, ftp_dir):
    path = str(ftp_dir.remote / 'file.bin')
    (ftp_dir.local / 'file.bin').write_bytes(FTP_DATA)

    res = _ftp(flight, FileRead, 'read', file_path=path, offset=0, size=10)

    assert not res.success
    assert res.r_errno == errno.EBADF


def test_ftp_checksum(flight, ftp_dir):
    (ftp_dir.local / 'file.bin').write_bytes(FTP_DATA)

    res = _ftp(flight, FileChecksum, 'checksum', file_path=str(ftp_dir.remote / 'file.bin'))

    assert res.success, os.strerror(res.r_errno)
    assert res.crc32 == nuttx_crc32(FTP_DATA)


def test_ftp_rename(flight, ftp_dir):
    (ftp_dir.local / 'old.bin').write_bytes(FTP_DATA)

    res = _ftp(
        flight, FileRename, 'rename',
        old_path=str(ftp_dir.remote / 'old.bin'), new_path=str(ftp_dir.remote / 'new.bin'),
    )

    assert res.success, os.strerror(res.r_errno)
    assert not (ftp_dir.local / 'old.bin').exists()
    assert (ftp_dir.local / 'new.bin').read_bytes() == FTP_DATA

    # there is no old file any more
    res = _ftp(
        flight, FileRename, 'rename',
        old_path=str(ftp_dir.remote / 'old.bin'), new_path=str(ftp_dir.remote / 'other.bin'),
    )
    assert not res.success


def test_ftp_remove(flight, ftp_dir):
    (ftp_dir.local / 'file.bin').write_bytes(FTP_DATA)

    res = _ftp(flight, FileRemove, 'remove', file_path=str(ftp_dir.remote / 'file.bin'))

    assert res.success, os.strerror(res.r_errno)
    assert not (ftp_dir.local / 'file.bin').exists()

    res = _ftp(flight, FileRemove, 'remove', file_path=str(ftp_dir.remote / 'file.bin'))
    assert not res.success


def test_ftp_mkdir_and_rmdir(flight, ftp_dir):
    remote = str(ftp_dir.remote / 'sub')
    local = ftp_dir.local / 'sub'

    res = _ftp(flight, FileMakeDir, 'mkdir', dir_path=remote)
    assert res.success, os.strerror(res.r_errno)
    assert local.is_dir()

    # it exists already
    res = _ftp(flight, FileMakeDir, 'mkdir', dir_path=remote)
    assert not res.success

    # only an empty directory is removed
    (local / 'file.bin').write_bytes(FTP_DATA)
    res = _ftp(flight, FileRemoveDir, 'rmdir', dir_path=remote)
    assert not res.success
    assert local.is_dir()

    (local / 'file.bin').unlink()
    res = _ftp(flight, FileRemoveDir, 'rmdir', dir_path=remote)
    assert res.success, os.strerror(res.r_errno)
    assert not local.exists()


def test_ftp_parameters_file(flight):
    # ArduPilot gives all its parameters as one packed file
    path = '@PARAM/param.pck'
    res = _ftp(flight, FileOpen, 'open', file_path=path, mode=FileOpen.Request.MODE_READ)
    assert res.success, os.strerror(res.r_errno)
    size = res.size

    try:
        # the size is the upper limit, the file ends where the parameters do
        res = _ftp(flight, FileRead, 'read', file_path=path, offset=0, size=size)
        assert res.success, os.strerror(res.r_errno)
        data = bytes(res.data)
    finally:
        res = _ftp(flight, FileClose, 'close', file_path=path)
    assert res.success, os.strerror(res.r_errno)

    assert 1000 < len(data) <= size
    magic, _, total = struct.unpack_from('<HHH', data)
    assert magic == 0x671B
    assert total > 500


def _mav(flight, cwd, *args):
    """Run the mav tool against the MAVROS of the flight."""
    ret = subprocess.run(
        [sys.executable, '-m', 'mavros.cmd', *(str(a) for a in args)],
        cwd=cwd,
        env=flight.env,
        stdin=subprocess.DEVNULL,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        timeout=120.0,
    )
    return ret.returncode, ret.stdout


def test_ftp_mav_tool(flight, ftp_dir, tmp_path):
    (tmp_path / 'local.bin').write_bytes(FTP_DATA)
    remote = ftp_dir.remote / 'remote.bin'

    code, out = _mav(flight, tmp_path, 'ftp', 'upload', '-q', 'local.bin', remote)
    assert code == 0, out
    assert (ftp_dir.local / 'remote.bin').read_bytes() == FTP_DATA

    code, out = _mav(flight, tmp_path, 'ftp', 'verify', 'local.bin', remote)
    assert (code, out) == (0, b'local.bin: OK\n')

    code, out = _mav(flight, tmp_path, 'ftp', 'ls', ftp_dir.remote)
    assert code == 0, out
    assert f'remote.bin\t{len(FTP_DATA)}\n'.encode() in out

    code, out = _mav(flight, tmp_path, 'ftp', 'download', '-q', remote, 'copy.bin')
    assert code == 0, out
    assert (tmp_path / 'copy.bin').read_bytes() == FTP_DATA

    code, out = _mav(flight, tmp_path, 'ftp', 'cat', remote)
    assert (code, out) == (0, FTP_DATA)

    (tmp_path / 'local.bin').write_bytes(FTP_DATA + b'more')
    code, out = _mav(flight, tmp_path, 'ftp', 'verify', 'local.bin', remote)
    assert (code, out) == (1, b'local.bin: FAULT\n')

    renamed = ftp_dir.remote / 'renamed.bin'
    code, out = _mav(flight, tmp_path, 'ftp', 'mv', remote, renamed)
    assert code == 0, out
    assert not (ftp_dir.local / 'remote.bin').exists()
    assert (ftp_dir.local / 'renamed.bin').read_bytes() == FTP_DATA

    code, out = _mav(flight, tmp_path, 'ftp', 'rename', renamed, remote)
    assert code == 0, out
    assert (ftp_dir.local / 'remote.bin').read_bytes() == FTP_DATA

    code, out = _mav(flight, tmp_path, 'ftp', 'rm', remote)
    assert code == 0, out
    assert not (ftp_dir.local / 'remote.bin').exists()


def test_takeoff_and_land(flight):
    res = flight.call(SetMode, '/mavros/set_mode', SetMode.Request(custom_mode='GUIDED'))
    assert res.mode_sent
    assert flight.wait(lambda: flight.state.mode == 'GUIDED', 20.0), flight.state.mode

    # The autopilot refuses to arm until its position estimate is ready.
    def arm():
        if flight.state.armed:
            return True
        res = flight.call(CommandBool, '/mavros/cmd/arming', CommandBool.Request(value=True))
        if not res.success:
            flight.wait(lambda: False, 2.0)
        return False

    assert flight.wait(arm, 180.0), 'the autopilot does not arm'

    res = flight.call(CommandTOL, '/mavros/cmd/takeoff', CommandTOL.Request(altitude=TAKEOFF_ALT))
    assert res.success

    def climbed():
        return flight.rel_alt is not None and flight.rel_alt > TAKEOFF_ALT - 1.0

    assert flight.wait(climbed, 60.0), f'relative altitude is {flight.rel_alt}'

    res = flight.call(SetMode, '/mavros/set_mode', SetMode.Request(custom_mode='LAND'))
    assert res.mode_sent

    assert flight.wait(lambda: not flight.state.armed, 120.0), 'still armed after landing'
    assert flight.rel_alt < 1.0
