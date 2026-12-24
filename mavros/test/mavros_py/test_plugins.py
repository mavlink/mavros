# -*- coding: utf-8 -*-
"""Names and types of everything the plugin modules talk to."""

from functools import cached_property
from unittest.mock import MagicMock

import pytest
import rcl_interfaces.srv
import std_srvs.srv
from mavros_msgs import srv

from .conftest import PLUGINS

#: Services of mavros plugins, as the C++ side names them
SERVICES = {
    ("system", "cli_set_mode"): (srv.SetMode, "set_mode"),
    ("system", "cli_set_stream_rate"): (srv.StreamRate, "set_stream_rate"),
    ("system", "cli_set_message_interval"): (
        srv.MessageInterval,
        "set_message_interval",
    ),
    ("system", "cli_get_vehicle_info"): (srv.VehicleInfoGet, "vehicle_info_get"),
    ("command", "cli_long"): (srv.CommandLong, "cmd/command"),
    ("command", "cli_int"): (srv.CommandInt, "cmd/command_int"),
    ("command", "cli_arming"): (srv.CommandBool, "cmd/arming"),
    ("command", "cli_set_home"): (srv.CommandHome, "cmd/set_home"),
    ("command", "cli_takeoff"): (srv.CommandTOL, "cmd/takeoff"),
    ("command", "cli_land"): (srv.CommandTOL, "cmd/land"),
    ("command", "cli_trigger_control"): (
        srv.CommandTriggerControl,
        "cmd/trigger_control",
    ),
    ("command", "cli_trigger_interval"): (
        srv.CommandTriggerInterval,
        "cmd/trigger_interval",
    ),
    ("param", "cli_list_parameters"): (
        rcl_interfaces.srv.ListParameters,
        "param/list_parameters",
    ),
    ("param", "cli_get_parameters"): (
        rcl_interfaces.srv.GetParameters,
        "param/get_parameters",
    ),
    ("param", "cli_set_parameters"): (
        rcl_interfaces.srv.SetParameters,
        "param/set_parameters",
    ),
    ("param", "cli_pull"): (srv.ParamPull, "param/pull"),
    ("param", "cli_set"): (srv.ParamSetV2, "param/set"),
    ("waypoint", "cli_pull"): (srv.WaypointPull, "mission/pull"),
    ("waypoint", "cli_push"): (srv.WaypointPush, "mission/push"),
    ("waypoint", "cli_clear"): (srv.WaypointClear, "mission/clear"),
    ("waypoint", "cli_set_current"): (srv.WaypointSetCurrent, "mission/set_current"),
    ("geofence", "cli_pull"): (srv.WaypointPull, "geofence/pull"),
    ("geofence", "cli_push"): (srv.WaypointPush, "geofence/push"),
    ("geofence", "cli_clear"): (srv.WaypointClear, "geofence/clear"),
    ("rallypoint", "cli_pull"): (srv.WaypointPull, "rallypoint/pull"),
    ("rallypoint", "cli_push"): (srv.WaypointPush, "rallypoint/push"),
    ("rallypoint", "cli_clear"): (srv.WaypointClear, "rallypoint/clear"),
    ("setpoint_trajectory", "reset"): (std_srvs.srv.Trigger, "setpoint_trajectory/reset"),
    ("ftp", "cli_open"): (srv.FileOpen, "ftp/open"),
    ("ftp", "cli_close"): (srv.FileClose, "ftp/close"),
    ("ftp", "cli_read"): (srv.FileRead, "ftp/read"),
    ("ftp", "cli_write"): (srv.FileWrite, "ftp/write"),
    ("ftp", "cli_truncate"): (srv.FileTruncate, "ftp/truncate"),
    ("ftp", "cli_listdir"): (srv.FileList, "ftp/list"),
    ("ftp", "cli_unlink"): (srv.FileRemove, "ftp/remove"),
    ("ftp", "cli_mkdir"): (srv.FileMakeDir, "ftp/mkdir"),
    ("ftp", "cli_rmdir"): (srv.FileRemoveDir, "ftp/rmdir"),
    ("ftp", "cli_rename"): (srv.FileRename, "ftp/rename"),
    ("ftp", "cli_checksum"): (srv.FileChecksum, "ftp/checksum"),
    ("ftp", "cli_reset"): (std_srvs.srv.Empty, "ftp/reset"),
}

#: Fixed in #2449: a tuple goes to rclpy in place of the service name
XFAIL = {("waypoint", "cli_set_current")}


def members(kind):
    """List (plugin, attribute) of all cached properties, or of all subscribe methods."""
    for plugin, plugin_class in PLUGINS.items():
        for name in dir(plugin_class):
            attr = getattr(plugin_class, name)
            if kind == "property" and isinstance(attr, cached_property):
                yield plugin, name
            elif kind == "subscribe" and name.startswith("subscribe"):
                yield plugin, name


def params(keys):
    return [
        pytest.param(
            *key,
            id=".".join(key),
            marks=[pytest.mark.xfail(reason="#2449")] if key in XFAIL else [],
        )
        for key in sorted(keys)
    ]


@pytest.mark.parametrize("plugin, name", params(SERVICES))
def test_service_client(fake_node, plugin, name):
    srv_type, srv_name = SERVICES[(plugin, name)]

    cli = getattr(PLUGINS[plugin](fake_node), name)

    assert cli.srv_name == f"mavros/{srv_name}"
    assert cli.type is srv_type
    cli.wait_for_service.assert_called_once()


def test_every_service_client_is_listed():
    clients = {
        key for key in members("property") if not key[1].startswith("pub_")
    }

    assert clients == set(SERVICES)


@pytest.mark.parametrize(
    "plugin, name",
    params(key for key in members("property") if key[1].startswith("pub_")),
)
def test_publisher(fake_node, plugin, name):
    pub = getattr(PLUGINS[plugin](fake_node), name)

    assert pub.topic_name.startswith("mavros/")
    assert hasattr(pub.type, "get_fields_and_field_types"), "not a message type"


@pytest.mark.parametrize("plugin, name", params(members("subscribe")))
def test_subscription(fake_node, plugin, name):
    callback = MagicMock()

    sub = getattr(PLUGINS[plugin](fake_node), name)(callback)

    assert sub.topic_name.startswith("mavros/")
    assert sub.callback is callback
    assert hasattr(sub.type, "get_fields_and_field_types"), "not a message type"

    # QoS can be given
    sub = getattr(PLUGINS[plugin](fake_node), name)(callback, qos_profile=3)
    assert sub.qos_profile == 3


@pytest.mark.parametrize(
    "plugin, name, topic",
    [
        ("system", "subscribe_state", "state"),
        ("system", "subscribe_statustest", "statustext/recv"),
        ("system", "pub_statustext", "statustext/send"),
        ("param", "subscribe_events", "param/event"),
        ("waypoint", "subscribe_points", "mission/waypoints"),
        ("geofence", "subscribe_points", "geofence/fences"),
        ("rallypoint", "subscribe_points", "rallypoint/rallypoints"),
        ("global_position", "subscribe_fix", "global_position/global"),
        ("global_position", "subscribe_raw_fix", "global_position/raw/fix"),
        ("local_position", "subscribe_pose", "local_position/pose"),
        ("setpoint_position", "pub_local", "setpoint_position/local"),
        ("setpoint_raw", "pub_attitude", "setpoint_raw/attitude"),
        ("setpoint_raw", "subscribe_target_local", "setpoint_raw/target_local"),
        ("setpoint_velocity", "pub_cmd_vel", "setpoint_velocity/cmd_vel"),
        ("setpoint_trajectory", "subscribe_desired", "setpoint_trajectory/desired"),
    ],
)
def test_topic_names(fake_node, plugin, name, topic):
    endpoint = getattr(PLUGINS[plugin](fake_node), name)
    if name.startswith("subscribe"):
        endpoint = endpoint(MagicMock())

    assert endpoint.topic_name == f"mavros/{topic}"
