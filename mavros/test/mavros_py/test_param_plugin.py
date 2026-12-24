# -*- coding: utf-8 -*-

from unittest.mock import MagicMock, patch

import pytest
from mavros_msgs.msg import ParamEvent
from mavros_msgs.srv import ParamPull
from rcl_interfaces.msg import ParameterValue
from rclpy.parameter import Parameter

from mavros.base import PARAMETERS_QOS
from mavros.param import ParamDict, ParamPlugin


def event(name, value):
    return ParamEvent(
        param_id=name, value=Parameter(name, value=value).to_parameter_msg().value
    )


@pytest.fixture
def param(fake_node):
    plugin = ParamPlugin(fake_node)
    for name in ("cli_pull", "cli_list_parameters", "cli_get_parameters"):
        plugin.__dict__[name] = MagicMock(name=name)
    plugin.cli_pull.call.return_value = ParamPull.Response(
        success=True, param_received=2
    )
    return plugin


@pytest.mark.parametrize("force", [False, True])
def test_call_pull(param, force):
    ret = param.call_pull(force_pull=force)

    assert ret is param.cli_pull.call.return_value
    param.cli_pull.call.assert_called_once_with(ParamPull.Request(force_pull=force))


def test_call_pull_does_not_force_by_default(param):
    param.call_pull()

    param.cli_pull.call.assert_called_once_with(ParamPull.Request(force_pull=False))


def test_values_asks_for_the_list_when_events_are_few(param):
    listed = {
        "SYSID_THISMAV": Parameter("SYSID_THISMAV", value=1),
        "ACRO_RP_P": Parameter("ACRO_RP_P", value=4.5),
    }

    with (
        patch("mavros.param.call_list_parameters", return_value=list(listed)) as ls,
        patch("mavros.param.call_get_parameters", return_value=listed) as get,
        patch("mavros.utils.call_set_parameters") as set_,
    ):
        values = param.values

        assert isinstance(values, ParamDict)
        assert {k: p.value for k, p in values.items()} == {
            "SYSID_THISMAV": 1,
            "ACRO_RP_P": 4.5,
        }
        # what the FCU has is not sent back to it
        set_.assert_not_called()

        # made once
        assert param.values is values

    param.cli_pull.call.assert_called_once_with(ParamPull.Request(force_pull=False))
    ls.assert_called_once_with(node=param.node, client=param.cli_list_parameters)
    get.assert_called_once_with(
        node=param.node, client=param.cli_get_parameters, names=list(listed)
    )

    sub = param._event_sub
    assert (sub.type, sub.topic_name) == (ParamEvent, "mavros/param/event")
    assert sub.qos_profile is PARAMETERS_QOS


def test_values_filled_by_events(param):
    def pull(req):
        # the plugin publishes an event for each parameter it receives
        for i in range(10):
            param._event_sub.callback(event(f"P{i}", i))
        return ParamPull.Response(success=True, param_received=10)

    param.cli_pull.call.side_effect = pull

    with (
        patch("mavros.param.call_list_parameters") as ls,
        patch("mavros.utils.call_set_parameters") as set_,
    ):
        values = param.values

    assert {k: p.value for k, p in values.items()} == {f"P{i}": i for i in range(10)}
    ls.assert_not_called()
    set_.assert_not_called()


def test_values_follow_events(param):
    with (
        patch("mavros.param.call_list_parameters", return_value=[]),
        patch("mavros.param.call_get_parameters", return_value={}),
        patch("mavros.utils.call_set_parameters") as set_,
    ):
        values = param.values
        param._event_sub.callback(event("ACRO_RP_P", 4.5))
        param._event_sub.callback(event("ACRO_RP_P", 5.0))

    assert values["ACRO_RP_P"].value == 5.0
    assert values.ACRO_RP_P.name == "ACRO_RP_P"
    set_.assert_not_called()


def test_ParamDict_update_sends_one_request():
    pm = ParamDict()
    pm._pm = MagicMock()

    with patch("mavros.utils.call_set_parameters", return_value={}) as set_:
        pm.update({"A": 1, "B": ParameterValue(type=3, double_value=2.5)}, C=True)

    set_.assert_called_once()
    assert set_.call_args.kwargs["node"] is pm._pm._node
    assert set_.call_args.kwargs["client"] is pm._pm.cli_set_parameters
    sent = {p.name: p.value for p in set_.call_args.kwargs["parameters"]}
    assert sent == {"A": 1, "B": 2.5, "C": True}
    assert pm["B"].value == 2.5


def test_ParamDict_set_rejected():
    pm = ParamDict()
    pm._pm = MagicMock()
    rejected = {"A": MagicMock(successful=False, reason="read only")}

    with patch("mavros.utils.call_set_parameters", return_value=rejected):
        with pytest.raises(ValueError, match="A: read only"):
            pm["A"] = 1

        with pytest.raises(AttributeError, match="A: read only"):
            pm.A = 1
