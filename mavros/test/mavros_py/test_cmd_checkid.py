# -*- coding: utf-8 -*-
"""mav checkid."""

from mavros_msgs.msg import Mavlink

from mavros.cmd.checkid import ROUTER_QOS
from mavros.cmd.utils import common_dialect


def router_sends(mav, *messages):
    """Deliver the messages on subscription, and the report right after them."""

    def subscribe(msg_type, topic, callback, qos):
        for sysid, compid, msgid in messages:
            callback(Mavlink(sysid=sysid, compid=compid, msgid=msgid))

    mav.client.cli.create_subscription.side_effect = subscribe
    mav.client.cli.create_timer.side_effect = lambda period, callback: callback()


def test_target_is_seen(mav):
    router_sends(mav, (1, 1, 0), (1, 1, 30), (1, 1, 0), (255, 190, 0))

    ret = mav("checkid", "--watch-time", 2)

    assert ret.exit_code == 0, ret.output
    assert "Router topic: /uas1/mavlink_source, target: 1.1" in ret.output
    assert "OK. I got messages from 1.1." in ret.output
    assert "Received 4, from 2 addresses" in ret.output
    if common_dialect is not None:
        assert "    1.1   0 (HEARTBEAT), 30 (ATTITUDE)" in ret.output
        assert "255.190   0 (HEARTBEAT)" in ret.output

    create_subscription = mav.client.cli.create_subscription
    assert create_subscription.call_args.args[0] is Mavlink
    assert create_subscription.call_args.args[1] == "/uas1/mavlink_source"
    assert create_subscription.call_args.args[3] is ROUTER_QOS
    assert mav.client.cli.create_timer.call_args.args[0] == 2.0


def test_target_is_missing(mav):
    mav.client.uas_settings.target_system_id = 2
    router_sends(mav, (1, 1, 0), (1, 1, 60000))

    ret = mav("checkid")

    assert ret.exit_code == 0, ret.output
    assert "ERROR. I got 1 addresses, but not your target 2.1" in ret.output
    assert "60000" in ret.output
    assert mav.client.cli.create_timer.call_args.args[0] == 15.0


def test_nothing_received(mav):
    router_sends(mav)

    ret = mav("checkid")

    assert ret.exit_code == 0, ret.output
    assert "ERROR. I got 0 addresses, but not your target 1.1" in ret.output
    assert "Received 0, from 0 addresses" in ret.output


def test_verbose_prints_messages(mav):
    router_sends(mav, (1, 1, 0))

    ret = mav("--verbose", "checkid")

    assert ret.exit_code == 0, ret.output
    assert "Msg: mavros_msgs.msg.Mavlink(" in ret.output
