# -*- coding: utf-8 -*-

import re

from mavros_msgs.srv import CommandBool


def test_help_lists_the_tools(mav):
    ret = mav("--help")

    assert ret.exit_code == 0
    for name in ("checkid", "cmd", "ftp", "param", "safety", "sys", "wp"):
        assert re.search(rf"^  {name}\s", ret.output, re.M), name

    # help does not need a node
    assert mav.client.init_kwargs is None
    mav.rclpy.init.assert_not_called()


def test_default_options(mav):
    mav.client.command.cli_arming.call.return_value = CommandBool.Response(success=True)

    ret = mav("safety", "arm")

    assert ret.exit_code == 0
    assert mav.client.init_kwargs == {
        "node_name": None,
        "mavros_ns": "mavros",
        "verbose": False,
    }
    mav.rclpy.init.assert_called_once_with()
    mav.client.start_spinner.assert_called_once_with()
    mav.client.system.wait_fcu_connection.assert_not_called()

    # on exit: shutdown, then wait for the spinner thread
    mav.rclpy.shutdown.assert_called_once_with()
    mav.client.start_spinner.return_value.join.assert_called_once_with()


def test_options(mav):
    mav.client.command.cli_arming.call.return_value = CommandBool.Response(success=True)

    ret = mav(
        "--node-name", "cli", "--mavros-ns", "/uas2", "--verbose", "safety", "arm"
    )

    assert ret.exit_code == 0
    assert mav.client.init_kwargs == {
        "node_name": "cli",
        "mavros_ns": "/uas2",
        "verbose": True,
    }
    assert "Calling: " in ret.output
    assert "Command done." in ret.output


def test_options_from_environment(mav, monkeypatch):
    monkeypatch.setenv("MAVCLI_NODE_NAME", "envcli")
    monkeypatch.setenv("MAVCLI_MAVROS_NS", "/uas3")
    monkeypatch.setenv("MAVCLI_VERBOSE", "1")

    mav("safety", "arm")

    assert mav.client.init_kwargs == {
        "node_name": "envcli",
        "mavros_ns": "/uas3",
        "verbose": True,
    }


def test_wait_fcu(mav):
    mav.client.command.cli_arming.call.return_value = CommandBool.Response(success=True)

    ret = mav("--wait-fcu", "2.5", "safety", "arm")

    assert ret.exit_code == 0
    mav.client.system.wait_fcu_connection.assert_called_once_with(2.5)


def test_failed_command_still_shuts_down(mav):
    mav.client.command.cli_arming.call.return_value = CommandBool.Response(
        success=False
    )

    ret = mav("safety", "arm")

    assert ret.exit_code == 1
    mav.rclpy.shutdown.assert_called_once_with()


def test_version(mav):
    ret = mav("--version")

    assert ret.exit_code == 0
    assert re.fullmatch(r"MAVROS Version: \d+\.\d+\.\d+\n", ret.output)
    mav.rclpy.init.assert_not_called()
