# -*- coding: utf-8 -*-
"""mav wp."""

import io
import shutil

import pytest
from mavros_msgs.msg import Waypoint, WaypointList
from mavros_msgs.srv import (
    WaypointClear,
    WaypointPull,
    WaypointPush,
    WaypointSetCurrent,
)

import mavros.cmd.mission as mission_module
from mavros.mission import QGroundControlPlan, QGroundControlWPL

from .conftest import TESTDATA

ACCESSORS = ("waypoint", "geofence", "rallypoint")

# cmd/mission.py calls fault_echo() without ctx in these places
FAULT_ECHO_WITHOUT_CTX = pytest.mark.xfail(
    raises=AttributeError,
    reason="fault_echo() is called without ctx, see #2449",
)


@pytest.fixture(autouse=True)
def with_prettytable(monkeypatch):
    """Give the tests a table, optional prettytable may be not installed."""

    class Table:
        def __init__(self, field_names):
            self.rows = [field_names]

        def add_row(self, row):
            self.rows.append(row)

        def __str__(self):
            return "\n".join(" | ".join(str(v) for v in row) for row in self.rows)

    monkeypatch.setattr(mission_module, "PrettyTable", Table, raising=False)
    monkeypatch.setattr(mission_module, "no_prettytable", False)


@pytest.fixture
def mission(monkeypatch, tmp_path):
    """Points of the test mission, the file is in the current directory."""
    shutil.copy(TESTDATA / "CMAC-circuit.txt", tmp_path / "mission.txt")
    monkeypatch.chdir(tmp_path)

    with (tmp_path / "mission.txt").open() as fd:
        return QGroundControlWPL().load(fd).mission


def answer(mav, client, response):
    for accessor in ACCESSORS:
        getattr(getattr(mav.client, accessor), client).call.return_value = response


def called(mav, client):
    """Accessors whose service was called."""
    return [
        accessor
        for accessor in ACCESSORS
        if getattr(getattr(mav.client, accessor), client).call.called
    ]


def pushed(mav, accessor="waypoint"):
    cli = getattr(mav.client, accessor).cli_push
    cli.call.assert_called_once()
    return cli.call.call_args.args[0]


@pytest.mark.parametrize(
    "args, expected",
    [
        ((), ACCESSORS),
        (("-M",), ("geofence", "rallypoint")),
        (("--no-fence", "--no-rally"), ("waypoint",)),
        (("-M", "-F", "-R"), ()),
    ],
)
def test_pull(mav, args, expected):
    answer(mav, "cli_pull", WaypointPull.Response(success=True, wp_received=3))

    ret = mav("wp", "pull", *args)

    assert ret.exit_code == 0
    assert ret.output == ""
    assert called(mav, "cli_pull") == list(expected)
    if expected:
        cli = getattr(mav.client, expected[0]).cli_pull
        cli.call.assert_called_once_with(WaypointPull.Request())


def test_pull_failed(mav):
    answer(mav, "cli_pull", WaypointPull.Response(success=False))

    ret = mav("wp", "pull")

    assert ret.exit_code == 1
    assert "Request failed" in ret.output
    # stops at the first failure
    assert called(mav, "cli_pull") == ["waypoint"]


@pytest.mark.parametrize(
    "args, expected",
    [
        ((), ACCESSORS),
        (("-F", "-R"), ("waypoint",)),
        (("--no-mission",), ("geofence", "rallypoint")),
    ],
)
def test_clear(mav, args, expected):
    answer(mav, "cli_clear", WaypointClear.Response(success=True))

    ret = mav("wp", "clear", *args)

    assert ret.exit_code == 0
    assert called(mav, "cli_clear") == list(expected)
    cli = getattr(mav.client, expected[0]).cli_clear
    cli.call.assert_called_once_with(WaypointClear.Request())


def test_clear_failed(mav):
    answer(mav, "cli_clear", WaypointClear.Response(success=False))

    ret = mav("wp", "clear")

    assert ret.exit_code == 1
    assert "Request failed" in ret.output


def test_setcur(mav):
    cli = mav.client.waypoint.cli_set_current
    cli.call.return_value = WaypointSetCurrent.Response(success=True)

    ret = mav("wp", "setcur", 7)

    assert ret.exit_code == 0
    cli.call.assert_called_once_with(WaypointSetCurrent.Request(wp_seq=7))


@FAULT_ECHO_WITHOUT_CTX
def test_setcur_failed(mav):
    cli = mav.client.waypoint.cli_set_current
    cli.call.return_value = WaypointSetCurrent.Response(success=False)

    ret = mav("wp", "setcur", 99)

    assert ret.exit_code == 1
    assert "Request failed" in ret.output


def points():
    return WaypointList(
        current_seq=1,
        waypoints=[
            Waypoint(frame=0, command=16, x_lat=47.5, y_long=8.5, z_alt=500.0),
            Waypoint(
                frame=3, command=22, is_current=True, autocontinue=True, param1=15.0
            ),
            Waypoint(frame=250, command=60000),
        ],
    )


@pytest.mark.parametrize(
    "flag, accessor",
    [(None, "waypoint"), ("--mission", "waypoint"), ("--fence", "geofence"),
     ("--rally", "rallypoint")],
)  # fmt: skip
def test_show(mav, flag, accessor):
    subscribe = getattr(mav.client, accessor).subscribe_points
    subscribe.side_effect = lambda cb: cb(points())

    ret = mav("wp", "show", *([flag] if flag else []))

    assert ret.exit_code == 0, ret.output
    lines = ret.output.splitlines()
    assert lines[0].startswith("# | Curr | Auto | Frame | Command | P1")
    assert lines[1] == (
        "0 | No | No | GAA (0) | WAYPOINT (16) | 0.0 | 0.0 | 0.0 | 0.0 | 47.5 | 8.5 | 500.0"
    )
    assert lines[2].startswith("1 | Yes | Yes | GRA (3) | TAKEOFF (22) | 15.0")
    assert lines[3].startswith("2 | No | No | UNK (250) | UNK (60000)")
    assert called(mav, "cli_pull") == []


def test_show_pulls_first(mav):
    answer(mav, "cli_pull", WaypointPull.Response(success=True))
    mav.client.geofence.subscribe_points.side_effect = lambda cb: cb(points())

    ret = mav("wp", "show", "--fence", "--pull")

    assert ret.exit_code == 0, ret.output
    assert called(mav, "cli_pull") == ["geofence"]


def test_show_times_out(mav, no_wait):
    no_wait(mission_module)

    ret = mav("wp", "show")

    assert ret.exit_code == 1
    assert "Topic timed out" in ret.output


def test_show_needs_prettytable(mav, monkeypatch):
    monkeypatch.setattr(mission_module, "no_prettytable", True)

    ret = mav("wp", "show")

    assert ret.exit_code == 1
    assert "Warning: 'show' action disabled" in ret.output
    assert "Show command require prettytable module!" in ret.output
    mav.client.waypoint.subscribe_points.assert_not_called()


def test_load(mav, mission):
    answer(mav, "cli_push", WaypointPush.Response(success=True, wp_transfered=7))

    ret = mav("--verbose", "wp", "load", "mission.txt")

    assert ret.exit_code == 0, ret.output
    assert "Waypoint(s) transferred: 7" in ret.output
    # a WPL file has neither fence nor rally points
    assert called(mav, "cli_push") == ["waypoint"]
    assert pushed(mav) == WaypointPush.Request(start_index=0, waypoints=mission)


def test_load_no_mission(mav, mission):
    ret = mav("wp", "load", "-M", "mission.txt")

    assert ret.exit_code == 0, ret.output
    assert called(mav, "cli_push") == []


@pytest.mark.parametrize(
    "args, start, end",
    [
        (("-s", 2, "-e", 4), 2, 4),
        (("-s", 2), 2, None),
        (("-s", 3, "-e", 3), 3, 4),
    ],
)
def test_load_partial(mav, mission, args, start, end):
    answer(mav, "cli_push", WaypointPush.Response(success=True))

    ret = mav("wp", "load", *args, "mission.txt")

    assert ret.exit_code == 0, ret.output
    assert called(mav, "cli_push") == ["waypoint"]
    assert pushed(mav) == WaypointPush.Request(
        start_index=start, waypoints=mission[start:end]
    )


def test_load_preserve_home(mav, mission):
    answer(mav, "cli_push", WaypointPush.Response(success=True))
    home = Waypoint(frame=0, command=16, x_lat=47.5, y_long=8.5, z_alt=500.0)
    mav.client.waypoint.subscribe_points.side_effect = lambda cb: cb(
        WaypointList(waypoints=[home, Waypoint()])
    )

    ret = mav("--verbose", "wp", "load", "-p", "mission.txt")

    assert ret.exit_code == 0, ret.output
    assert "HOME location: latitude: 47.5, longitude: 8.5, altitude: 500.0" in ret.output
    assert pushed(mav).waypoints == [home] + mission[1:]


def test_load_preserve_home_without_home(mav, mission):
    answer(mav, "cli_push", WaypointPush.Response(success=True))
    mav.client.waypoint.subscribe_points.side_effect = lambda cb: cb(WaypointList())

    ret = mav("wp", "load", "-p", "mission.txt")

    assert ret.exit_code == 0, ret.output
    assert "Failed to get WP0! WP0 will be loaded from file." in ret.output
    assert pushed(mav).waypoints == mission


@FAULT_ECHO_WITHOUT_CTX
def test_load_preserve_home_times_out(mav, mission, no_wait):
    no_wait(mission_module)

    ret = mav("wp", "load", "-p", "mission.txt")

    assert ret.exit_code == 1
    assert "Topic timed out" in ret.output
    assert called(mav, "cli_push") == []


@FAULT_ECHO_WITHOUT_CTX
def test_load_failed(mav, mission):
    answer(mav, "cli_push", WaypointPush.Response(success=False))

    ret = mav("wp", "load", "mission.txt")

    assert ret.exit_code == 1
    assert "Request failed" in ret.output


def test_load_needs_a_file(mav, mission):
    ret = mav("wp", "load", "missing.txt")

    assert ret.exit_code == 2
    assert called(mav, "cli_push") == []


def test_dump(mav, mission, tmp_path):
    answer(mav, "cli_pull", WaypointPull.Response(success=True))
    mav.client.waypoint.points = mission

    ret = mav("wp", "dump", "out.txt")

    assert ret.exit_code == 0, ret.output
    # a WPL file keeps the mission only
    assert called(mav, "cli_pull") == ["waypoint"]
    with (tmp_path / "out.txt").open() as fd:
        assert QGroundControlWPL().load(fd).mission == mission


def test_dump_no_mission(mav, mission):
    ret = mav("wp", "dump", "-M", "out.txt", catch_exceptions=True)

    # nothing to write: WPL cannot be empty
    assert isinstance(ret.exception, AssertionError)
    assert called(mav, "cli_pull") == []


@pytest.mark.parametrize(
    "file_format, name, expected",
    [
        ("wpl", "a.plan", QGroundControlWPL),
        ("plan", "a.txt", QGroundControlPlan),
        (None, "a.plan", QGroundControlPlan),
        (None, "a.txt", QGroundControlWPL),
        (None, "a.waypoints", QGroundControlWPL),
    ],
)
def test_file_format(file_format, name, expected):
    file_ = io.StringIO()
    file_.name = name

    assert type(mission_module.get_wp_file_io(None, file_format, file_)) is expected


@pytest.mark.parametrize("option", ["-wpl", "--qgc-wpl"])
def test_file_format_option(mav, mission, tmp_path, option):
    shutil.copy(tmp_path / "mission.txt", tmp_path / "mission.plan")
    answer(mav, "cli_push", WaypointPush.Response(success=True))

    ret = mav("wp", "load", option, "mission.plan")

    assert ret.exit_code == 0, ret.output
    assert pushed(mav).waypoints == mission
