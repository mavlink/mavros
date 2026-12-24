# -*- coding: utf-8 -*-

import io

import pytest
from mavros_msgs.msg import Waypoint, WaypointList

import mavros.mission
from mavros.base import STATE_QOS, ServiceWaitTimeout
from mavros.mission import (
    GeofencePlugin,
    PlanFile,
    QGroundControlPlan,
    QGroundControlWPL,
    RallypointPlugin,
    WaypointPlugin,
)

from .conftest import TESTDATA

MISSION = [
    Waypoint(
        frame=Waypoint.FRAME_GLOBAL, command=16, is_current=True, autocontinue=True,
        x_lat=47.397742, y_long=8.545594, z_alt=488.0,
    ),
    Waypoint(
        frame=Waypoint.FRAME_GLOBAL_REL_ALT, command=22, autocontinue=True,
        param1=15.0, param4=-1.5, z_alt=10.0,
    ),
    Waypoint(frame=Waypoint.FRAME_GLOBAL_REL_ALT, command=20),
]  # fmt: skip


def test_wpl_save_and_load():
    wpl = QGroundControlWPL()
    wpl.mission = MISSION
    out = io.StringIO(newline="")

    wpl.save(out)

    lines = out.getvalue().split("\r\n")
    assert lines[0] == "QGC WPL 120"
    assert lines[1] == "0\t1\t0\t16\t0.0\t0.0\t0.0\t0.0\t47.397742\t8.545594\t488.0\t1"
    assert lines[2] == "1\t0\t3\t22\t15.0\t0.0\t0.0\t-1.5\t0.0\t0.0\t10.0\t1"
    assert lines[3] == "2\t0\t3\t20\t0.0\t0.0\t0.0\t0.0\t0.0\t0.0\t0.0\t0"
    assert lines[4:] == [""]

    loaded = QGroundControlWPL().load(io.StringIO(out.getvalue(), newline=""))
    assert loaded.mission == MISSION
    assert loaded.fence is None
    assert loaded.rally is None


def test_wpl_test_file_survives_a_round_trip():
    with (TESTDATA / "CMAC-circuit.txt").open() as fd:
        mission = QGroundControlWPL().load(fd).mission

    wpl = QGroundControlWPL()
    wpl.mission = mission
    out = io.StringIO(newline="")
    wpl.save(out)

    assert QGroundControlWPL().load(io.StringIO(out.getvalue())).mission == mission


def test_wpl_load_skips_comments_and_needs_the_header():
    text = "# comment\nQGC WPL 110\n# another\n0\t1\t0\t16\t0\t0\t0\t0\t1.5\t2.5\t3.5\t1\n"

    (wp,) = QGroundControlWPL().load(io.StringIO(text)).mission
    assert (wp.x_lat, wp.y_long, wp.z_alt, wp.is_current) == (1.5, 2.5, 3.5, True)

    # version not known: the file is not read
    text = text.replace("WPL 110", "WPL 999")
    with pytest.raises(ValueError):
        QGroundControlWPL().load(io.StringIO(text))


@pytest.mark.parametrize("field", ["fence", "rally"])
def test_wpl_keeps_the_mission_only(field):
    wpl = QGroundControlWPL()
    wpl.mission = MISSION
    setattr(wpl, field, [Waypoint()])

    with pytest.raises(AssertionError):
        wpl.save(io.StringIO())


def test_wpl_save_needs_a_mission():
    with pytest.raises(AssertionError, match="empty mission"):
        QGroundControlWPL().save(io.StringIO())


@pytest.mark.parametrize("file_class", [PlanFile, QGroundControlPlan])
def test_plan_file_is_not_implemented(file_class):
    with pytest.raises(NotImplementedError):
        file_class().load(io.StringIO())

    with pytest.raises(NotImplementedError):
        file_class().save(io.StringIO())


@pytest.mark.parametrize(
    "plugin_class, topic",
    [
        (WaypointPlugin, "mavros/mission/waypoints"),
        (GeofencePlugin, "mavros/geofence/fences"),
        (RallypointPlugin, "mavros/rallypoint/rallypoints"),
    ],
)
def test_points(fake_node, monkeypatch, plugin_class, topic):
    plugin = plugin_class(fake_node)
    subscriptions = []

    def subscribe(msg_type, name, callback, qos_profile):
        subscriptions.append((msg_type, name, qos_profile))
        # the topic is latched: the list comes right away
        callback(WaypointList(waypoints=MISSION))
        return object()

    monkeypatch.setattr(fake_node, "create_subscription", subscribe)

    assert plugin.points == MISSION
    assert subscriptions == [(WaypointList, topic, STATE_QOS)]

    # subscribed once, the cache follows the topic
    assert plugin.points == MISSION
    assert len(subscriptions) == 1


def test_points_follow_updates(fake_node):
    plugin = WaypointPlugin(fake_node)
    plugin._points_sub = object()
    plugin._points = MISSION[:1]

    assert plugin.points == MISSION[:1]


def test_points_time_out(fake_node, monkeypatch):
    monkeypatch.setattr(mavros.mission, "SERVICE_WAIT_TIMEOUT", 0.01)
    plugin = WaypointPlugin(fake_node)

    with pytest.raises(ServiceWaitTimeout, match="mavros/mission/waypoints"):
        plugin.points
