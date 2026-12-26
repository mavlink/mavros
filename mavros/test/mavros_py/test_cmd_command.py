# -*- coding: utf-8 -*-
"""mav safety and mav cmd."""

import pytest
from mavros_msgs.srv import (
    CommandBool,
    CommandHome,
    CommandInt,
    CommandLong,
    CommandTOL,
    CommandTriggerControl,
    CommandTriggerInterval,
)
from sensor_msgs.msg import NavSatFix

import mavros.cmd.cmd as cmd_module


def sent(client_mock):
    """Request that the command sent to the service."""
    client_mock.call.assert_called_once()
    return client_mock.call.call_args.args[0]


@pytest.mark.parametrize("command, value", [("arm", True), ("disarm", False)])
def test_safety_arm_disarm(mav, command, value):
    cli = mav.client.command.cli_arming
    cli.call.return_value = CommandBool.Response(success=True, result=0)

    ret = mav("safety", command)

    assert ret.exit_code == 0
    assert ret.output == ""
    assert sent(cli) == CommandBool.Request(value=value)


def test_safety_arm_rejected(mav):
    cli = mav.client.command.cli_arming
    cli.call.return_value = CommandBool.Response(success=False, result=4)

    ret = mav("safety", "arm")

    assert ret.exit_code == 1
    assert "Request failed. Check mavros logs. ACK: 4" in ret.output


def test_safety_kill(mav):
    cli = mav.client.command.cli_long
    cli.call.return_value = CommandLong.Response(success=True)

    ret = mav("safety", "kill")

    assert ret.exit_code == 0
    # MAV_CMD_COMPONENT_ARM_DISARM, forced disarm
    assert sent(cli) == CommandLong.Request(command=400, param2=21196.0)


def test_cmd_long(mav):
    cli = mav.client.command.cli_long
    cli.call.return_value = CommandLong.Response(success=True)

    ret = mav("cmd", "long", "-c", "-b", 176, 1, 2, 3, 4, 5, 6, 7.5)

    assert ret.exit_code == 0
    assert sent(cli) == CommandLong.Request(
        broadcast=True,
        command=176,
        confirmation=1,
        param1=1.0,
        param2=2.0,
        param3=3.0,
        param4=4.0,
        param5=5.0,
        param6=6.0,
        param7=7.5,
    )


def test_cmd_long_defaults_and_failure(mav):
    cli = mav.client.command.cli_long
    cli.call.return_value = CommandLong.Response(success=False, result=2)

    ret = mav("cmd", "long", 176, 0, 0, 0, 0, 0, 0, 0)

    assert ret.exit_code == 1
    assert sent(cli) == CommandLong.Request(command=176)


def test_cmd_long_needs_all_params(mav):
    ret = mav("cmd", "long", 176, 0, 0)

    assert ret.exit_code == 2
    mav.client.command.cli_long.call.assert_not_called()


def test_cmd_int(mav):
    cli = mav.client.command.cli_int
    cli.call.return_value = CommandInt.Response(success=True)

    ret = mav("cmd", "int", "-c", "-a", "-f", 6, 192, 1, 2, 3, 4, 473977420, 85455940, 10.5)

    assert ret.exit_code == 0
    assert sent(cli) == CommandInt.Request(
        command=192,
        frame=6,
        current=1,
        autocontinue=1,
        param1=1.0,
        param2=2.0,
        param3=3.0,
        param4=4.0,
        x=473977420,
        y=85455940,
        z=10.5,
    )


def test_cmd_int_default_frame(mav):
    cli = mav.client.command.cli_int
    cli.call.return_value = CommandInt.Response(success=True)

    mav("cmd", "int", 192, 0, 0, 0, 0, 1, 2, 3)

    assert sent(cli).frame == 3
    assert sent(cli).broadcast is False


def test_cmd_set_home(mav):
    cli = mav.client.command.cli_set_home
    cli.call.return_value = CommandHome.Response(success=True)

    ret = mav("cmd", "set-home", "-c", 0, 0, 0)

    assert ret.exit_code == 0
    assert sent(cli) == CommandHome.Request(current_gps=True)

    cli.call.reset_mock()
    mav("cmd", "set-home", 47.5, 8.5, 500)
    assert sent(cli) == CommandHome.Request(
        current_gps=False, latitude=47.5, longitude=8.5, altitude=500.0
    )


def test_cmd_takeoff(mav):
    cli = mav.client.command.cli_takeoff
    cli.call.return_value = CommandTOL.Response(success=True)

    ret = mav("cmd", "takeoff", "--min-pitch", 15, "--yaw", 90, 47.5, 8.5, 20)

    assert ret.exit_code == 0
    assert sent(cli) == CommandTOL.Request(
        min_pitch=15.0, yaw=90.0, latitude=47.5, longitude=8.5, altitude=20.0
    )


def test_cmd_takeoff_requires_options(mav):
    ret = mav("cmd", "takeoff", 47.5, 8.5, 20)

    assert ret.exit_code == 2
    assert "--min-pitch" in ret.output


def test_cmd_land(mav):
    cli = mav.client.command.cli_land
    cli.call.return_value = CommandTOL.Response(success=True)

    ret = mav("cmd", "land", "--yaw", 90, 47.5, 8.5, 0)

    assert ret.exit_code == 0
    assert sent(cli) == CommandTOL.Request(yaw=90.0, latitude=47.5, longitude=8.5)


def publish_fix(mav):
    """Deliver a fix as soon as the command subscribes."""
    fix = NavSatFix(latitude=47.5, longitude=8.5, altitude=600.0)
    mav.client.global_position.subscribe_fix.side_effect = lambda cb: cb(fix)


def test_cmd_takeoff_cur(mav):
    cli = mav.client.command.cli_takeoff
    cli.call.return_value = CommandTOL.Response(success=True)
    publish_fix(mav)

    ret = mav("cmd", "takeoff-cur", "--min-pitch", 15, "--yaw", 90, 20)

    assert ret.exit_code == 0
    assert "Taking-off from current coord: Lat: 47.5, Long: 8.5" in ret.output
    assert sent(cli) == CommandTOL.Request(
        min_pitch=15.0, yaw=90.0, latitude=47.5, longitude=8.5, altitude=20.0
    )


def test_cmd_land_cur(mav):
    cli = mav.client.command.cli_land
    cli.call.return_value = CommandTOL.Response(success=True)
    publish_fix(mav)

    ret = mav("cmd", "land-cur", "--yaw", 90, 0)

    assert ret.exit_code == 0
    assert "Landing on current coord: Lat: 47.5, Long: 8.5" in ret.output
    assert sent(cli) == CommandTOL.Request(yaw=90.0, latitude=47.5, longitude=8.5)


@pytest.mark.parametrize(
    "args, client",
    [
        (("takeoff-cur", "--min-pitch", 15, "--yaw", 90, 20), "cli_takeoff"),
        (("land-cur", "--yaw", 90, 0), "cli_land"),
    ],
)
def test_cmd_cur_without_fix(mav, no_wait, args, client):
    no_wait(cmd_module)

    ret = mav("cmd", *args)

    assert ret.exit_code == 1
    assert "Topic timed out" in ret.output
    getattr(mav.client.command, client).call.assert_not_called()


@pytest.mark.parametrize(
    "args, service",
    [
        (("takeoff-cur", "--min-pitch", 15, "--yaw", 90, 20), "cli_takeoff"),
        (("land-cur", "--yaw", 90, 0), "cli_land"),
    ],
)
def test_cmd_cur_service_called_outside_fix_callback(mav, args, service):
    called_in_callback = []
    in_callback = False
    fix = NavSatFix(latitude=47.5, longitude=8.5, altitude=600.0)

    def subscribe_fix(cb):
        nonlocal in_callback
        in_callback = True
        cb(fix)
        in_callback = False

    def call(req):
        called_in_callback.append(in_callback)
        return CommandTOL.Response(success=True)

    cli = getattr(mav.client.command, service)
    cli.call.side_effect = call
    mav.client.global_position.subscribe_fix.side_effect = subscribe_fix

    ret = mav("cmd", *args)

    assert ret.exit_code == 0, ret.output
    assert called_in_callback == [False]


@pytest.mark.parametrize(
    "args, service",
    [
        (("takeoff-cur", "--min-pitch", 15, "--yaw", 90, 20), "cli_takeoff"),
        (("land-cur", "--yaw", 90, 0), "cli_land"),
    ],
)
def test_cmd_cur_service_rejected(mav, args, service):
    cli = getattr(mav.client.command, service)
    cli.call.return_value = CommandTOL.Response(success=False, result=4)
    publish_fix(mav)

    ret = mav("cmd", *args)

    assert ret.exit_code == 1
    assert "Request failed. Check mavros logs. ACK: 4 (MAV_RESULT_FAILED)" in ret.output
    assert "Topic timed out" not in ret.output


@pytest.mark.parametrize(
    "args, request_",
    [
        ((), {"trigger_enable": True}),
        (("-e",), {"trigger_enable": True}),
        (("-d",), {"trigger_enable": False}),
        (("-d", "-r", "-p"), {"sequence_reset": True, "trigger_pause": True}),
    ],
)
def test_cmd_trigger_control(mav, args, request_):
    cli = mav.client.command.cli_trigger_control
    cli.call.return_value = CommandTriggerControl.Response(success=True)

    ret = mav("cmd", "trigger-control", *args)

    assert ret.exit_code == 0
    assert sent(cli) == CommandTriggerControl.Request(**request_)


def test_cmd_trigger_interval(mav):
    cli = mav.client.command.cli_trigger_interval
    cli.call.return_value = CommandTriggerInterval.Response(success=True)

    ret = mav("cmd", "trigger-interval", "-c", 100, "-i", 2.5)

    assert ret.exit_code == 0
    assert sent(cli) == CommandTriggerInterval.Request(
        cycle_time=100.0, integration_time=2.5
    )
