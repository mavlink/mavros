#
# mavros
# Copyright 2026 Vladimir Ermakov, All rights reserved.
#
# This file is part of the mavros package and subject to the license terms
# in the top-level LICENSE file of the mavros repository.
# https://github.com/mavlink/mavros/tree/master/LICENSE.md
#
"""
MAVROS against a simulated ArduCopter: parameters, a mission, and a short flight.

Skipped unless MAVROS_TEST_SITL=1, because it downloads the pinned autopilot
binary. See README.md.
"""

import os
import pathlib
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from mavros_msgs.msg import State, Waypoint
from mavros_msgs.srv import (
    CommandBool,
    CommandTOL,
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
