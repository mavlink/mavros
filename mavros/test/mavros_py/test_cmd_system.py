# -*- coding: utf-8 -*-
"""mav sys."""

from unittest.mock import call

import pytest
from mavros_msgs.msg import State, VehicleInfo
from mavros_msgs.srv import MessageInterval, SetMode, StreamRate, VehicleInfoGet

import mavros.cmd.system as system_module


def test_mode_waits_for_the_new_mode(mav):
    system = mav.client.system

    def set_mode(req):
        # the FCU reports the old mode first, then the requested one
        state_cb = system.subscribe_state.call_args.args[0]
        state_cb(State(mode="MANUAL"))
        state_cb(State(mode="OFFBOARD"))
        return SetMode.Response(mode_sent=True)

    system.cli_set_mode.call.side_effect = set_mode

    ret = mav("sys", "mode", "-c", "offboard")

    assert ret.exit_code == 0
    assert ret.output == "Mode changed.\n"
    system.cli_set_mode.call.assert_called_once_with(
        SetMode.Request(base_mode=0, custom_mode="OFFBOARD")
    )


def test_mode_numeric_does_not_wait(mav):
    system = mav.client.system
    system.cli_set_mode.call.return_value = SetMode.Response(mode_sent=True)

    ret = mav("sys", "mode", "-b", 81, "-c", 4)

    assert ret.exit_code == 0
    system.subscribe_state.assert_not_called()
    system.cli_set_mode.call.assert_called_once_with(
        SetMode.Request(base_mode=81, custom_mode="4")
    )


def test_mode_not_sent(mav):
    mav.client.system.cli_set_mode.call.return_value = SetMode.Response(
        mode_sent=False
    )

    ret = mav("sys", "mode", "-b", 81)

    assert ret.exit_code == 1
    assert "Request failed" in ret.output


def test_mode_times_out(mav, no_wait):
    no_wait(system_module)
    mav.client.system.cli_set_mode.call.return_value = SetMode.Response(mode_sent=True)

    ret = mav("sys", "mode", "-c", "OFFBOARD")

    assert ret.exit_code == 1
    assert "Timed out!" in ret.output


def rate_request(stream_id, rate):
    return call(
        StreamRate.Request(stream_id=stream_id, message_rate=rate, on_off=rate != 0)
    )


def test_rate(mav):
    cli = mav.client.system.cli_set_stream_rate

    ret = mav("sys", "rate", "--all", 10, "--position", 0, "--extra3", 2)

    assert ret.exit_code == 0
    assert cli.call.call_args_list == [
        rate_request(StreamRate.Request.STREAM_ALL, 10),
        rate_request(StreamRate.Request.STREAM_POSITION, 0),
        rate_request(StreamRate.Request.STREAM_EXTRA3, 2),
    ]


def test_rate_every_stream(mav):
    cli = mav.client.system.cli_set_stream_rate

    ret = mav(
        "sys", "rate",
        "--raw-sensors", 1, "--ext-status", 2, "--rc-channels", 3,
        "--raw-controller", 4, "--extra1", 5, "--extra2", 6,
    )  # fmt: skip

    assert ret.exit_code == 0
    assert cli.call.call_args_list == [
        rate_request(StreamRate.Request.STREAM_RAW_SENSORS, 1),
        rate_request(StreamRate.Request.STREAM_EXTENDED_STATUS, 2),
        rate_request(StreamRate.Request.STREAM_RC_CHANNELS, 3),
        rate_request(StreamRate.Request.STREAM_RAW_CONTROLLER, 4),
        rate_request(StreamRate.Request.STREAM_EXTRA1, 5),
        rate_request(StreamRate.Request.STREAM_EXTRA2, 6),
    ]


def test_rate_custom_stream(mav):
    cli = mav.client.system.cli_set_stream_rate

    ret = mav("sys", "rate", "--stream-id", 42, 5)

    assert ret.exit_code == 0
    assert cli.call.call_args_list == [rate_request(42, 5)]


def test_rate_without_options_does_nothing(mav):
    ret = mav("sys", "rate")

    assert ret.exit_code == 0
    mav.client.system.cli_set_stream_rate.call.assert_not_called()


def test_message_interval(mav):
    cli = mav.client.system.cli_set_message_interval
    cli.call.return_value = MessageInterval.Response(success=True)

    ret = mav("sys", "message-interval", "--id", 33, "--rate", 12.5)

    assert ret.exit_code == 0
    assert ret.output == ""
    cli.call.assert_called_once_with(
        MessageInterval.Request(message_id=33, message_rate=12.5)
    )


def test_message_interval_failure(mav):
    cli = mav.client.system.cli_set_message_interval
    cli.call.return_value = MessageInterval.Response(success=False)

    ret = mav("sys", "message-interval", "--id", 33, "--rate", 12.5)

    assert ret.exit_code == 1
    assert "Request failed. Check mavros logs" in ret.output
    cli.call.assert_called_once_with(
        MessageInterval.Request(message_id=33, message_rate=12.5)
    )


def make_vehicle(sysid, compid, **kwargs):
    fields = {
        "available_info": (
            VehicleInfo.HAVE_INFO_HEARTBEAT
            | VehicleInfo.HAVE_INFO_AUTOPILOT_VERSION
        ),
        "autopilot": 12,
        "type": 2,
        "system_status": 4,
        "mode": "AUTO.MISSION",
        "mode_id": 65536,
        "base_mode": 81,
        "custom_mode": 0x12345678,
        "capabilities": 0x0000000000000001,
        "flight_sw_version": 0x010F0000,
        "middleware_sw_version": 0x01020304,
        "os_sw_version": 0x05060708,
        "board_version": 0x1234,
        "flight_custom_version": "0102030405060708",
        "vendor_id": 0x1209,
        "product_id": 0x5740,
        "uid": 0x0102030405060708,
    }
    fields.update(kwargs)
    return VehicleInfo(sysid=sysid, compid=compid, **fields)


def test_vehicle_info_target(mav):
    cli = mav.client.system.cli_get_vehicle_info
    cli.call.return_value = VehicleInfoGet.Response(
        success=True, vehicles=[make_vehicle(1, 1)]
    )

    ret = mav("sys", "vehicle-info")

    assert ret.exit_code == 0, ret.output
    cli.call.assert_called_once_with(
        VehicleInfoGet.Request(sysid=0, compid=0, get_all=False)
    )
    lines = ret.output.splitlines()
    assert lines[0] == "Vehicle 1.1"
    assert lines[1] == "  available_info: heartbeat, autopilot_version"
    assert lines[2].startswith("  autopilot: 12")
    assert lines[3].startswith("  type: 2")
    assert lines[4].startswith("  system_status: 4")
    assert lines[5:] == [
        "  mode: AUTO.MISSION",
        "  mode_id: 65536",
        "  base_mode: 81",
        "  custom_mode: 305419896",
        "  capabilities: 0x0000000000000001",
        "  flight_sw_version: 0x010f0000",
        "  middleware_sw_version: 0x01020304",
        "  os_sw_version: 0x05060708",
        "  board_version: 0x00001234",
        "  flight_custom_version: 0102030405060708",
        "  vendor_id: 0x1209",
        "  product_id: 0x5740",
        "  uid: 0x0102030405060708",
    ]


def test_vehicle_info_all(mav):
    cli = mav.client.system.cli_get_vehicle_info
    cli.call.return_value = VehicleInfoGet.Response(
        success=True,
        vehicles=[make_vehicle(1, 1), make_vehicle(2, 2, mode="OFFBOARD")],
    )

    ret = mav("sys", "vehicle-info", "--all")

    assert ret.exit_code == 0, ret.output
    cli.call.assert_called_once_with(
        VehicleInfoGet.Request(sysid=0, compid=0, get_all=True)
    )
    assert "Vehicle 1.1\n" in ret.output
    assert "\n\nVehicle 2.2\n" in ret.output
    assert "  mode: OFFBOARD\n" in ret.output


def test_vehicle_info_ids(mav):
    cli = mav.client.system.cli_get_vehicle_info
    cli.call.return_value = VehicleInfoGet.Response(
        success=True, vehicles=[make_vehicle(2, 3)]
    )

    ret = mav("sys", "vehicle-info", "--system-id", "2", "--component-id", "3")

    assert ret.exit_code == 0, ret.output
    cli.call.assert_called_once_with(
        VehicleInfoGet.Request(sysid=2, compid=3, get_all=False)
    )
    assert ret.output.startswith("Vehicle 2.3\n")


def test_vehicle_info_available_fields(mav):
    cli = mav.client.system.cli_get_vehicle_info
    cli.call.return_value = VehicleInfoGet.Response(
        success=True,
        vehicles=[
            make_vehicle(1, 1, available_info=VehicleInfo.HAVE_INFO_HEARTBEAT),
            make_vehicle(
                2,
                2,
                available_info=VehicleInfo.HAVE_INFO_AUTOPILOT_VERSION,
                capabilities=0x10,
            ),
        ],
    )

    ret = mav("sys", "vehicle-info", "--all")

    assert ret.exit_code == 0, ret.output
    first, second = ret.output.split("\n\n")
    assert "  mode: AUTO.MISSION" in first
    assert "capabilities:" not in first
    assert "autopilot:" not in second
    assert "  capabilities: 0x0000000000000010" in second


@pytest.mark.parametrize(
    "option",
    [
        ("--system-id", "0"),
        ("--system-id", "2"),
        ("--component-id", "0"),
        ("--component-id", "3"),
    ],
)
def test_vehicle_info_all_rejects_ids(mav, option):
    cli = mav.client.system.cli_get_vehicle_info

    ret = mav("sys", "vehicle-info", "--all", *option)

    assert ret.exit_code == 2
    assert "--all cannot be combined" in ret.output
    cli.call.assert_not_called()


@pytest.mark.parametrize("option", ["--system-id", "--component-id"])
def test_vehicle_info_id_range(mav, option):
    cli = mav.client.system.cli_get_vehicle_info

    ret = mav("sys", "vehicle-info", option, "256")

    assert ret.exit_code == 2
    assert "Invalid value" in ret.output
    cli.call.assert_not_called()


@pytest.mark.parametrize(
    "response",
    [
        VehicleInfoGet.Response(success=False),
        VehicleInfoGet.Response(success=True, vehicles=[]),
    ],
)
def test_vehicle_info_failure(mav, response):
    cli = mav.client.system.cli_get_vehicle_info
    cli.call.return_value = response

    ret = mav("sys", "vehicle-info")

    assert ret.exit_code == 1
    assert "No vehicle information yet" in ret.output


def test_vehicle_info_unknown_vehicle(mav):
    cli = mav.client.system.cli_get_vehicle_info
    cli.call.return_value = VehicleInfoGet.Response(success=False)

    ret = mav("sys", "vehicle-info", "--system-id", "9", "--component-id", "8")

    assert ret.exit_code == 1
    assert "Vehicle 9.8 is not known" in ret.output


def test_vehicle_info_system_id_only(mav):
    # the service takes the target only for 0.0: 2.0 would not be found
    cli = mav.client.system.cli_get_vehicle_info
    cli.call.return_value = VehicleInfoGet.Response(
        success=True, vehicles=[make_vehicle(2, 1)]
    )

    ret = mav("sys", "vehicle-info", "--system-id", "2")

    assert ret.exit_code == 0, ret.output
    cli.call.assert_called_once_with(
        VehicleInfoGet.Request(sysid=2, compid=1, get_all=False)
    )


@pytest.mark.parametrize(
    "args", [("--component-id", "1"), ("--system-id", "0", "--component-id", "1")]
)
def test_vehicle_info_component_id_needs_system_id(mav, args):
    cli = mav.client.system.cli_get_vehicle_info

    ret = mav("sys", "vehicle-info", *args)

    assert ret.exit_code == 2
    assert "--component-id needs --system-id" in ret.output
    cli.call.assert_not_called()


def test_vehicle_info_help(mav):
    ret = mav("sys", "--help")

    assert ret.exit_code == 0, ret.output
    assert "vehicle-info" in ret.output

    ret = mav("sys", "vehicle-info", "--help")

    assert ret.exit_code == 0, ret.output
    for option in ("--all", "--system-id", "--component-id"):
        assert option in ret.output
