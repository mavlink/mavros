# -*- coding: utf-8 -*-
"""mav sys."""

from unittest.mock import call

from mavros_msgs.msg import State
from mavros_msgs.srv import MessageInterval, SetMode, StreamRate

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
    ret = mav("sys", "message-interval", "--id", 33, "--rate", 12.5)

    assert ret.exit_code == 0
    mav.client.system.cli_set_message_interval.call.assert_called_once_with(
        MessageInterval.Request(message_id=33, message_rate=12.5)
    )
