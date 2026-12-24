# -*- coding: utf-8 -*-

from unittest.mock import MagicMock, patch

import pytest
import rclpy
from rclpy.parameter import Parameter
from std_msgs.msg import String
from std_srvs.srv import Trigger

import mavros
from mavros.base import (
    SENSOR_QOS,
    SERVICE_WAIT_TIMEOUT,
    PluginModule,
    ServiceWaitTimeout,
    UASParams,
    wait_for_service,
)

from .conftest import PLUGINS, FakeNode


def test_wait_for_service():
    client = MagicMock()
    client.wait_for_service.return_value = True

    wait_for_service(client, None)

    client.wait_for_service.assert_called_once_with(timeout_sec=SERVICE_WAIT_TIMEOUT)


@pytest.mark.parametrize("with_logger", [True, False])
def test_wait_for_service_times_out(with_logger):
    client = MagicMock(srv_name="/mavros/cmd/arming")
    client.wait_for_service.return_value = False
    lg = MagicMock() if with_logger else None

    with pytest.raises(ServiceWaitTimeout, match="/mavros/cmd/arming"):
        wait_for_service(client, lg)

    if lg:
        lg.error.assert_called_once()
        assert "/mavros/cmd/arming" in lg.error.call_args.args[0]


def test_UASParams_ids():
    params = UASParams(
        system_id=2, component_id=191, target_system_id=3, target_component_id=4
    )

    assert params.uas_ids == (2, 191)
    assert params.target_ids == (3, 4)
    assert UASParams().target_ids == (1, 1)


@pytest.mark.parametrize(
    "name, expected",
    [("state", "mavros/state"), (("cmd", "arming"), "mavros/cmd/arming")],
)
def test_PluginModule_names(fake_node, name, expected):
    plugin = PluginModule(fake_node)
    callback = MagicMock()

    assert plugin.node is fake_node
    assert plugin.get_logger() is fake_node.logger

    pub = plugin.create_publisher(String, name, SENSOR_QOS)
    assert (pub.type, pub.topic_name, pub.qos_profile) == (String, expected, SENSOR_QOS)

    sub = plugin.create_subscription(String, name, callback, 10)
    assert (sub.type, sub.topic_name, sub.callback) == (String, expected, callback)
    assert sub.qos_profile == 10

    cli = plugin.create_client(Trigger, name)
    assert (cli.type, cli.srv_name) == (Trigger, expected)
    cli.wait_for_service.assert_called_once_with(timeout_sec=SERVICE_WAIT_TIMEOUT)

    srv = plugin.create_service(Trigger, name, callback)
    assert (srv.type, srv.srv_name, srv.callback) == (Trigger, expected, callback)


def test_PluginModule_names_follow_the_namespace():
    plugin = PluginModule(FakeNode(mavros_ns="/uas1/mavros"))

    assert plugin.create_client(Trigger, ("a", "b")).srv_name == "/uas1/mavros/a/b"


def test_PluginModule_client_needs_the_service():
    plugin = PluginModule(FakeNode(services_ready=False))

    with pytest.raises(ServiceWaitTimeout, match="mavros/cmd/arming"):
        plugin.create_client(Trigger, ("cmd", "arming"))


def test_Client_plugin_modules(fake_node):
    properties = {
        name: prop
        for name, prop in vars(mavros.Client).items()
        if isinstance(prop, mavros.cached_property)
    }

    # the map the fake client of the cli tests is made from is complete
    assert set(properties) == set(PLUGINS)

    for name, prop in properties.items():
        plugin = prop.func(fake_node)
        assert type(plugin) is PLUGINS[name], name
        assert plugin.node is fake_node


@pytest.fixture
def client():
    rclpy.init(args=[])
    client = mavros.Client(mavros_ns="/uas1/mavros")
    try:
        yield client
    finally:
        client.destroy_node()
        rclpy.shutdown()


def test_Client_node(client):
    assert client.get_name().startswith("mavpy_")
    assert len(client.get_name()) == len("mavpy_") + 4
    assert client.mavros_ns == "/uas1/mavros"
    assert client.get_topic("cmd", "arming") == "/uas1/mavros/cmd/arming"

    # made once
    assert client.system is client.system
    assert client.system.node is client


def test_Client_uas_settings(client):
    values = {
        "uas_url": "/uas1",
        "fcu_protocol": "v2.0",
        "system_id": 2,
        "component_id": 191,
        "target_system_id": 3,
        "target_component_id": 4,
        "plugin_allowlist": ["sys_*"],
        "plugin_denylist": [],
    }
    parameters = {k: Parameter(k, value=v) for k, v in values.items()}

    with patch("mavros.utils.call_get_parameters", return_value=parameters) as get:
        settings = client.uas_settings
        assert client.uas_settings is settings

    get.assert_called_once_with(
        node=client, node_name="/uas1/mavros", names=list(values)
    )
    assert settings == UASParams(**values)
