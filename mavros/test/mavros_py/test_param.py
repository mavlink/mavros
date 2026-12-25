# -*- coding: utf-8 -*-

import datetime
import io
import pathlib
from unittest.mock import MagicMock, patch

import pytest

from mavros.param import (
    MavProxyParam,
    MissionPlannerParam,
    ParamDict,
    Parameter,
    QGroundControlParam,
)


def test_ParamDict_get():
    pm = ParamDict()
    pm._pm = MagicMock()

    tv1 = Parameter("TEST1", value=1)
    tv2 = Parameter("TEST2", value=2.0)

    pm.setdefault("TEST1", tv1)
    pm.setdefault("TEST2", tv2.value)

    assert pm["TEST1"].value == 1
    assert pm.TEST2.value == 2.0

    with pytest.raises(KeyError):
        pm["NO_KEY"]

    with pytest.raises(AttributeError):
        pm.NO_ATTR


def test_ParamDict_set():
    pm = ParamDict()
    pm._pm = MagicMock()
    pm._pm._node = MagicMock()
    pm._pm.cli_set_parameters = MagicMock(return_value=None)

    tv1 = Parameter("TEST1", value=1)
    tv2 = Parameter("TEST2", value=2.0)

    with patch("mavros.utils.call_set_parameters", MagicMock(return_value={})) as csp:
        pm["TEST1"] = tv1

        csp.assert_called_once_with(
            node=pm._pm._node, client=pm._pm.cli_set_parameters, parameters=[tv1]
        )

    with patch("mavros.utils.call_set_parameters", MagicMock(return_value={})) as csp:
        pm.TEST2 = tv2

        csp.assert_called_once_with(
            node=pm._pm._node, client=pm._pm.cli_set_parameters, parameters=[tv2]
        )

    with patch("mavros.utils.call_set_parameters", MagicMock(return_value={})) as csp:
        pm.TEST_B = True
        pm.TEST_I = 3
        pm.TEST_F = 4.0

        csp.assert_called()
        assert pm.TEST_B.value is True
        assert pm.TEST_I.value == 3
        assert pm.TEST_F.value == 4.0

    with patch("mavros.utils.call_set_parameters", MagicMock(return_value={})) as csp:
        pm.setdefault("TEST_D", 5)

        csp.assert_not_called()
        assert pm.TEST_D.value == 5


def test_ParamDict_del():
    pm = ParamDict()
    pm._pm = MagicMock()

    pm.setdefault("TEST1", 1)
    pm.setdefault("TEST2", 2.0)

    del pm["TEST1"]
    del pm.TEST2

    with pytest.raises(KeyError):
        del pm["NO_KEY"]

    with pytest.raises(AttributeError):
        del pm.NO_ATTR


@pytest.mark.parametrize(
    "file_class,file_name,expected_len",
    [
        (
            MavProxyParam,
            "mavproxy.parm",
            1296,
        ),
        (
            MissionPlannerParam,
            "missionplanner.parm",
            353,
        ),
        (
            QGroundControlParam,
            "qgroundcontrol.params",
            1296,
        ),
    ],
)
def test_ParamFile_load(file_class, file_name, expected_len):
    file_path = pathlib.Path(__file__).parent / "testdata" / file_name

    with file_path.open() as file_:
        pf = file_class().load(file_)

    assert expected_len == len(pf.parameters)


def test_ParamFile_load_scientific_notation():
    # QGC writes small float parameters in shortest round-trip form, e.g. 1e-06.
    qgc_file = io.StringIO(
        "# Onboard parameters for Vehicle 1\n"
        "#\n"
        "# Vehicle-Id Component-Id Name Value Type\n"
        "1\t1\tSENS_BOARD_X_OFF\t1e-06\t9\n"
        "1\t1\tBAT1_V_CHARGED\t25.0\t9\n"
        "1\t1\tSYS_AUTOSTART\t4001\t6\n"
    )
    pf = QGroundControlParam().load(qgc_file)

    assert pf.parameters["SENS_BOARD_X_OFF"].value == 1e-06
    assert isinstance(pf.parameters["SENS_BOARD_X_OFF"].value, float)
    assert pf.parameters["BAT1_V_CHARGED"].value == 25.0
    assert isinstance(pf.parameters["SYS_AUTOSTART"].value, int)

    mavproxy_file = io.StringIO("SENS_BOARD_X_OFF   1e-06\nSYS_AUTOSTART   4001\n")
    pf = MavProxyParam().load(mavproxy_file)

    assert pf.parameters["SENS_BOARD_X_OFF"].value == 1e-06
    assert isinstance(pf.parameters["SYS_AUTOSTART"].value, int)


SAVE_PARAMS = {
    "TEST_I": Parameter("TEST_I", value=100),
    "TEST_F": Parameter("TEST_F", value=1e3),
}

SAVE_STAMP = datetime.datetime.now()


@pytest.mark.parametrize(
    "file_class,expected_output",
    [
        (
            MavProxyParam,
            f"""\
#NOTE: {SAVE_STAMP.strftime("%d.%m.%Y %T")}\r\n\
TEST_I 100\r\n\
TEST_F 1000.0\r\n\
""",
        ),
        (
            MissionPlannerParam,
            f"""\
#NOTE: {SAVE_STAMP.strftime("%d.%m.%Y %T")}\r\n\
TEST_I,100\r\n\
TEST_F,1000.0\r\n\
""",
        ),
        (
            QGroundControlParam,
            f"""\
# NOTE: {SAVE_STAMP.strftime("%d.%m.%Y %T")}\n\
# Onboard parameters saved by mavparam for (2.1)\n\
# MAV ID\tCOMPONENT ID\tPARAM NAME\tVALUE\t(TYPE)\n\
2\t1\tTEST_I\t100\t6\n\
2\t1\tTEST_F\t1000.0\t9\n\
""",
        ),
    ],
)
def test_ParamFile_save(file_class, expected_output):
    pf = file_class()
    pf.parameters = SAVE_PARAMS
    pf.tgt_system = 2
    # save() stamps with now() only when unset; pin it so the test cannot
    # straddle a second boundary between collection and execution.
    pf.stamp = SAVE_STAMP

    out = io.StringIO()
    pf.save(out)

    assert expected_output == out.getvalue()
    assert pf.skipped == []


@pytest.mark.parametrize(
    "file_class", [MavProxyParam, MissionPlannerParam, QGroundControlParam]
)
def test_ParamFile_save_skips_not_numbers(file_class):
    # values of the extended parameter protocol
    pf = file_class()
    pf.parameters = {
        "TEXT": Parameter("TEXT", value="some, text"),
        **SAVE_PARAMS,
        "BYTES": Parameter("BYTES", value=[b"\x01", b"\x02"]),
    }

    out = io.StringIO()
    pf.save(out)
    assert pf.skipped == ["TEXT", "BYTES"]

    out.seek(0)
    loaded = file_class().load(out).parameters
    assert {k: p.value for k, p in loaded.items()} == {"TEST_I": 100, "TEST_F": 1e3}

    # the list is of the last save
    pf.parameters = SAVE_PARAMS
    pf.save(io.StringIO())
    assert pf.skipped == []
