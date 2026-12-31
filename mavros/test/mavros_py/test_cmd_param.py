# -*- coding: utf-8 -*-
"""mav param."""

import io
import shutil
from unittest.mock import MagicMock, patch

import pytest
from mavros_msgs.msg import ParamEvent
from mavros_msgs.srv import ParamPull
from rclpy.parameter import Parameter

import mavros.cmd.param as param_module
from mavros.param import (
    MavProxyParam,
    MissionPlannerParam,
    ParamDict,
    QGroundControlParam,
)

from .conftest import TESTDATA


@pytest.fixture
def local(monkeypatch, tmp_path):
    for name in ("mavproxy.parm", "missionplanner.parm", "qgroundcontrol.params"):
        shutil.copy(TESTDATA / name, tmp_path / name)
    monkeypatch.chdir(tmp_path)
    return tmp_path


@pytest.fixture
def values(mav):
    """Parameters of the FCU, set requests go to the returned mock."""
    pm = ParamDict()
    pm._pm = MagicMock(name="ParamPlugin")
    pm.setdefault("SYSID_THISMAV", 1)
    pm.setdefault("ACRO_RP_P", 4.5)
    mav.client.param.values = pm

    with patch("mavros.utils.call_set_parameters", return_value={}) as call_set:
        yield call_set


def test_get(mav, values):
    ret = mav("param", "get", "ACRO_RP_P")

    assert ret.exit_code == 0
    assert ret.output == "4.5\n"
    values.assert_not_called()


def test_get_unknown(mav, values):
    ret = mav("param", "get", "NOPE", catch_exceptions=True)

    assert isinstance(ret.exception, KeyError)


@pytest.mark.parametrize(
    "name, text, value",
    [
        ("SYSID_THISMAV", "2", 2),
        ("SYSID_THISMAV", "-2", -2),
        ("ACRO_RP_P", "5.25", 5.25),
        ("ACRO_RP_P", "1.5e-3", 0.0015),
    ],
)
def test_set(mav, values, name, text, value):
    ret = mav("param", "set", "--", name, text)

    assert ret.exit_code == 0, ret.output
    assert ret.output == f"{value}\n"
    values.assert_called_once()
    (sent,) = values.call_args.kwargs["parameters"]
    assert (sent.name, sent.value) == (name, value)


def test_set_string_parameter(mav, values):
    # a parameter of the extended parameter protocol
    mav.client.param.values.setdefault("WIFI_SSID", "net")

    # its value is a text, also when it looks like a number
    for text in ("other net", "5.25", "42"):
        values.reset_mock()
        ret = mav("param", "set", "WIFI_SSID", text)

        assert ret.exit_code == 0, ret.output
        assert ret.output == f"{text}\n"
        (sent,) = values.call_args.kwargs["parameters"]
        assert (sent.name, sent.value) == ("WIFI_SSID", text)


def test_set_not_a_number(mav, values):
    ret = mav("param", "set", "SYSID_THISMAV", "one", catch_exceptions=True)

    assert isinstance(ret.exception, ValueError)
    values.assert_not_called()


def make_event(name, value):
    return ParamEvent(
        param_id=name, value=Parameter(name, value=value).to_parameter_msg().value
    )


def test_watch_all_events(mav, no_wait):
    no_wait(param_module)
    events = (("EKF_STATUS", 1), ("SYSID_THISMAV", 2), ("STRING_PARAM", "hello"))

    def subscribe(callback):
        for name, value in events:
            callback(make_event(name, value))

    mav.client.param.subscribe_events.side_effect = subscribe

    ret = mav("param", "watch")

    assert ret.exit_code == 0, ret.output
    assert ret.output == "EKF_STATUS 1\nSYSID_THISMAV 2\nSTRING_PARAM hello\n"
    mav.client.param.subscribe_events.assert_called_once()
    mav.client.param.call_pull.assert_not_called()
    mav.client.param.cli_set.assert_not_called()


@pytest.mark.parametrize(
    "patterns, events, expected",
    [
        (
            ("EKF_*",),
            [
                ("EKF_STATUS", 1),
                ("SYSID_THISMAV", 2),
                ("EKF_RATE", 3.5),
                ("EKF2_RATE", 4.0),
            ],
            "EKF_STATUS 1\nEKF_RATE 3.5\n",
        ),
        (
            ("EKF_*", "*_RATE"),
            [
                ("EKF_STATUS", 1),
                ("EKF_RATE", 3.5),
                ("SYSID_RATE", 50),
                ("OTHER", 0),
            ],
            "EKF_STATUS 1\nEKF_RATE 3.5\nSYSID_RATE 50\n",
        ),
        (
            ("EKF_?ATE", "SYSID_*"),
            [("EKF_RATE", 3.5), ("SYSID_THISMAV", 1), ("EKF_STATUS", 0)],
            "EKF_RATE 3.5\nSYSID_THISMAV 1\n",
        ),
        (("NOPE_*",), [("EKF_STATUS", 1)], ""),
        (
            ("SYSID_THISMAV",),
            [("SYSID_THISMAV", 1), ("SYSID_THISMAV2", 2)],
            "SYSID_THISMAV 1\n",
        ),
    ],
)
def test_watch_patterns(mav, no_wait, patterns, events, expected):
    no_wait(param_module)

    def subscribe(callback):
        for name, value in events:
            callback(make_event(name, value))

    mav.client.param.subscribe_events.side_effect = subscribe

    ret = mav("param", "watch", *patterns)

    assert ret.exit_code == 0, ret.output
    assert ret.output == expected
    mav.client.param.call_pull.assert_not_called()
    mav.client.param.cli_set.assert_not_called()


def test_help_lists_watch(mav):
    ret = mav("param", "watch", "--help")

    assert ret.exit_code == 0, ret.output
    assert "PATTERN" in ret.output

    ret = mav("param", "--help")

    assert ret.exit_code == 0, ret.output
    assert "watch" in ret.output


@pytest.mark.parametrize(
    "error, exit_code",
    [
        # the reader of the output is gone: `mav param watch | head -1`
        (BrokenPipeError(32, "Broken pipe"), 0),
        (RuntimeError("no output"), 1),
    ],
)
def test_watch_ends_on_output_error(mav, no_wait, monkeypatch, error, exit_code):
    # the callback runs in the spinner thread, an exception must not stay there
    no_wait(param_module)
    echo = MagicMock(side_effect=error)
    monkeypatch.setattr(param_module.click, "echo", echo)

    def subscribe(callback):
        callback(make_event("A_1", 1))
        callback(make_event("A_2", 2))

    mav.client.param.subscribe_events.side_effect = subscribe

    ret = mav("param", "watch", catch_exceptions=True)

    assert ret.exit_code == exit_code, ret.output
    assert ret.exception is (None if exit_code == 0 else error)
    # nothing is printed after the error
    echo.assert_called_once()


def test_watch_ctrl_c_exits_cleanly(mav, monkeypatch):
    class InterruptEvent:
        def wait(self):
            raise KeyboardInterrupt

    monkeypatch.setattr(param_module.threading, "Event", InterruptEvent)

    ret = mav("param", "watch")

    assert ret.exit_code == 0, ret.output
    assert "Aborted" not in ret.output
    mav.client.param.call_pull.assert_not_called()


@pytest.mark.parametrize(
    "args, expected",
    [
        (("mavproxy.parm",), 353),  # no format, not .txt: Mission Planner
        (("-mpx", "mavproxy.parm"), 1296),
        (("--mavproxy", "mavproxy.parm"), 1296),
        (("missionplanner.parm",), 353),
        (("-mp", "missionplanner.parm"), 353),
        (("-qgc", "qgroundcontrol.params"), 1296),
    ],
)
def test_load(mav, local, args, expected):
    if args == ("mavproxy.parm",):
        shutil.copy(local / "missionplanner.parm", local / "mavproxy.parm")

    ret = mav("--verbose", "param", "load", *args)

    assert ret.exit_code == 0, ret.output
    assert f"Parameters sent: {expected}" in ret.output
    mav.client.param.values.update.assert_called_once()
    sent = mav.client.param.values.update.call_args.args[0]
    assert len(sent) == expected
    assert all(isinstance(p, Parameter) for p in sent.values())


def test_dump(mav, local, values):
    ret = mav("--verbose", "param", "dump", "-mp", "out.parm")

    assert ret.exit_code == 0, ret.output
    assert "Parameters received: 2" in ret.output
    mav.client.param.call_pull.assert_not_called()

    with (local / "out.parm").open() as fd:
        loaded = MissionPlannerParam().load(fd).parameters

    assert {k: p.value for k, p in loaded.items()} == {
        "SYSID_THISMAV": 1,
        "ACRO_RP_P": 4.5,
    }


def test_dump_leaves_out_not_numbers(mav, local, values):
    mav.client.param.values.setdefault("WIFI_SSID", "net, with a comma")
    mav.client.param.values.setdefault("BIG", 1 << 40)

    ret = mav("param", "dump", "-mp", "out.parm")

    assert ret.exit_code == 0, ret.output
    assert "Not saved, the file format holds numbers only: WIFI_SSID\n" in ret.output

    with (local / "out.parm").open() as fd:
        loaded = MissionPlannerParam().load(fd).parameters

    assert {k: p.value for k, p in loaded.items()} == {
        "SYSID_THISMAV": 1,
        "ACRO_RP_P": 4.5,
        "BIG": 1 << 40,
    }


def test_dump_force_pulls(mav, local, values):
    mav.client.param.call_pull.return_value = ParamPull.Response(
        success=True, param_received=2
    )

    ret = mav("param", "dump", "--force", "out.parm")

    assert ret.exit_code == 0, ret.output
    mav.client.param.call_pull.assert_called_once_with(force_pull=True)


def test_dump_force_pull_failed_keeps_file(mav, local, values):
    out = local / "out.parm"
    out.write_text("old parameters\n")
    mav.client.param.call_pull.return_value = ParamPull.Response(
        success=False, param_received=0
    )

    ret = mav("param", "dump", "--force", "out.parm")

    assert ret.exit_code == 1
    assert "Request failed" in ret.output
    assert out.read_text() == "old parameters\n"


def test_dump_qgc_has_target_ids(mav, local, values):
    mav.client.uas_settings.target_system_id = 3
    mav.client.uas_settings.target_component_id = 4

    ret = mav("param", "dump", "out.txt")

    assert ret.exit_code == 0, ret.output
    lines = (local / "out.txt").read_text().splitlines()
    assert "3\t4\tSYSID_THISMAV\t1\t6" in lines


@pytest.mark.parametrize(
    "file_format, name, expected",
    [
        ("mp", "a.txt", MissionPlannerParam),
        ("qgc", "a.parm", QGroundControlParam),
        ("mpx", "a.txt", MavProxyParam),
        (None, "a.txt", QGroundControlParam),
        (None, "a.parm", MissionPlannerParam),
        (None, "a.params", MissionPlannerParam),
    ],
)
def test_file_format(mav, file_format, name, expected):
    file_ = io.StringIO()
    file_.name = name
    mav.client.uas_settings.target_system_id = 3
    mav.client.uas_settings.target_component_id = 4

    pf = param_module.get_param_file_io(mav.client, file_format, file_)

    assert type(pf) is expected
    assert (pf.tgt_system, pf.tgt_component) == (3, 4)
