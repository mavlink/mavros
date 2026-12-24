# -*- coding: utf-8 -*-
"""Fixtures to test the library and the mav tool without a ROS graph."""

import pathlib
from unittest.mock import MagicMock

import pytest
from click.testing import CliRunner

import mavros.cmd
from mavros.base import BaseNode, UASParams

TESTDATA = pathlib.Path(__file__).parent / "testdata"

#: Plugin modules of mavros.Client, by the name of its property
PLUGINS = {
    "system": mavros.system.SystemPlugin,
    "command": mavros.command.CommandPlugin,
    "param": mavros.param.ParamPlugin,
    "waypoint": mavros.mission.WaypointPlugin,
    "geofence": mavros.mission.GeofencePlugin,
    "rallypoint": mavros.mission.RallypointPlugin,
    "setpoint_accel": mavros.setpoint.SetpointAccelPlugin,
    "setpoint_attitude": mavros.setpoint.SetpointAttitudePlugin,
    "setpoint_position": mavros.setpoint.SetpointPositionPlugin,
    "setpoint_raw": mavros.setpoint.SetpointRawPlugin,
    "setpoint_trajectory": mavros.setpoint.SetpointTrajectoryPlugin,
    "setpoint_velocity": mavros.setpoint.SetpointVelocityPlugin,
    "ftp": mavros.ftp.FTPPlugin,
    "global_position": mavros.global_position.GlobalPositionPlugin,
    "local_position": mavros.local_position.LocalPositionPlugin,
}


class FakeNode:
    """Stand-in for mavros.Client: records what a plugin module creates."""

    def __init__(self, mavros_ns: str = "mavros", services_ready: bool = True):
        self._ns = mavros_ns
        self.services_ready = services_ready
        self.logger = MagicMock(name="logger")

    get_topic = BaseNode.get_topic

    def get_logger(self):
        return self.logger

    def _endpoint(self, kind, type_, name, **attrs):
        # rclpy takes a string here, anything else is an error of the caller
        assert isinstance(name, str), f"{kind} name is not a string: {name!r}"
        ep = MagicMock(name=f"{kind}:{name}")
        ep.type = type_
        for k, v in attrs.items():
            setattr(ep, k, v)
        return ep

    def create_client(self, srv_type, srv_name, **kwargs):
        cli = self._endpoint("client", srv_type, srv_name, srv_name=srv_name)
        cli.wait_for_service.return_value = self.services_ready
        return cli

    def create_service(self, srv_type, srv_name, callback, **kwargs):
        return self._endpoint(
            "service", srv_type, srv_name, srv_name=srv_name, callback=callback
        )

    def create_publisher(self, msg_type, topic, qos_profile, **kwargs):
        return self._endpoint(
            "publisher", msg_type, topic, topic_name=topic, qos_profile=qos_profile
        )

    def create_subscription(self, msg_type, topic, callback, qos_profile, **kwargs):
        return self._endpoint(
            "subscription",
            msg_type,
            topic,
            topic_name=topic,
            callback=callback,
            qos_profile=qos_profile,
        )


@pytest.fixture
def fake_node():
    return FakeNode()


class FakeCliClient(mavros.cmd.CliClient):
    """CliClient of the mav tool with a mock in place of mavros.Client."""

    def __init__(self):
        self.cli = MagicMock(name="Client")
        self.cli.uas_settings = UASParams(uas_url="/uas1")

        # plugin modules have only what the real ones have
        for name, plugin_class in PLUGINS.items():
            setattr(self.cli, name, MagicMock(name=name, spec=plugin_class))
        self.verbose = False
        self.init_kwargs = None


class Mav:
    """Runs the mav tool in-process: mav("safety", "arm") gives click's Result."""

    def __init__(self, client: FakeCliClient, rclpy_mock: MagicMock):
        self.client = client
        self.rclpy = rclpy_mock
        self.runner = CliRunner()

    def __call__(self, *args, **kwargs):
        kwargs.setdefault("catch_exceptions", False)
        return self.runner.invoke(mavros.cmd.cli, [str(a) for a in args], **kwargs)


@pytest.fixture
def mav(monkeypatch):
    """
    Mav tool with a fake client.

    Set what the services answer on mav.client before the call, for example
    mav.client.command.cli_arming.call.return_value.
    """
    client = FakeCliClient()
    rclpy_mock = MagicMock(name="rclpy")

    def make_client(**kwargs):
        client.init_kwargs = kwargs
        client.verbose = kwargs["verbose"]
        return client

    monkeypatch.setattr(mavros.cmd, "CliClient", make_client)
    monkeypatch.setattr(mavros.cmd, "rclpy", rclpy_mock)
    return Mav(client, rclpy_mock)


@pytest.fixture
def no_wait(monkeypatch):
    """Make threading.Event.wait() of a cli module give up at once."""

    def patch(module):
        class Event:
            def __init__(self):
                self.flag = False

            def set(self):  # noqa A003
                self.flag = True

            def is_set(self):
                return self.flag

            def wait(self, timeout=None):
                return self.flag

        monkeypatch.setattr(module.threading, "Event", Event)

    return patch
