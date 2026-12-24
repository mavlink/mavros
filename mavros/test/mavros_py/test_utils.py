# -*- coding: utf-8 -*-

from unittest.mock import MagicMock

import pytest
import rclpy.time
from rcl_interfaces.msg import ParameterType, ParameterValue, SetParametersResult
from rcl_interfaces.srv import GetParameters, ListParameters, SetParameters
from rclpy.parameter import Parameter

from mavros import utils
from mavros.base import SERVICE_WAIT_TIMEOUT, ServiceWaitTimeout


def test_system_now():
    assert utils.system_clock() is utils.system_clock()

    t1 = utils.system_now()
    t2 = utils.system_now()
    assert isinstance(t1, rclpy.time.Time)
    assert t2 >= t1


def test_parameter_from_parameter_value():
    value = ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=7)

    p = utils.parameter_from_parameter_value("SYSID", value)

    assert (p.name, p.value, p.type_) == ("SYSID", 7, Parameter.Type.INTEGER)


def client_answering(response):
    client = MagicMock()
    client.wait_for_service.return_value = True
    client.call.return_value = response
    return client


def test_call_list_parameters():
    response = ListParameters.Response()
    response.result.names = ["a", "b"]
    client = client_answering(response)

    names = utils.call_list_parameters(node=MagicMock(), client=client, prefixes=["x"])

    assert names == ["a", "b"]
    client.wait_for_service.assert_called_once_with(timeout_sec=SERVICE_WAIT_TIMEOUT)
    client.call.assert_called_once_with(ListParameters.Request(prefixes=["x"]))


def test_call_get_parameters():
    client = client_answering(
        GetParameters.Response(
            values=[
                ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=7),
                ParameterValue(type=ParameterType.PARAMETER_STRING, string_value="v"),
            ]
        )
    )

    ret = utils.call_get_parameters(node=MagicMock(), client=client, names=["a", "b"])

    assert {k: (p.name, p.value) for k, p in ret.items()} == {
        "a": ("a", 7),
        "b": ("b", "v"),
    }
    client.call.assert_called_once_with(GetParameters.Request(names=["a", "b"]))


def test_call_set_parameters():
    ok = SetParametersResult(successful=True)
    bad = SetParametersResult(successful=False, reason="read only")
    client = client_answering(SetParameters.Response(results=[ok, bad]))
    parameters = [Parameter("a", value=1), Parameter("b", value=2.5)]

    ret = utils.call_set_parameters(
        node=MagicMock(), client=client, parameters=parameters
    )

    assert ret == {"a": ok, "b": bad}
    client.call.assert_called_once_with(
        SetParameters.Request(parameters=[p.to_parameter_msg() for p in parameters])
    )


@pytest.mark.parametrize(
    "func, srv_type, name",
    [
        (utils.call_list_parameters, ListParameters, "list_parameters"),
        (utils.call_get_parameters, GetParameters, "get_parameters"),
        (utils.call_set_parameters, SetParameters, "set_parameters"),
    ],
)
def test_client_is_made_from_the_node_name(func, srv_type, name):
    node = MagicMock()
    node.create_client.return_value = client_answering(srv_type.Response())

    func(node=node, node_name="/uas1/mavros")

    node.create_client.assert_called_once_with(srv_type, f"/uas1/mavros/{name}")


def test_no_service():
    client = MagicMock(srv_name="/mavros/get_parameters")
    client.wait_for_service.return_value = False

    with pytest.raises(ServiceWaitTimeout):
        utils.call_get_parameters(node=MagicMock(), client=client, names=["a"])

    client.call.assert_not_called()


def test_call_set_parameters_check_and_raise():
    ok = SetParametersResult(successful=True)
    client = client_answering(SetParameters.Response(results=[ok]))

    utils.call_set_parameters_check_and_raise(
        node=MagicMock(), client=client, parameters=[Parameter("a", value=1)]
    )

    client.call.return_value = SetParameters.Response(
        results=[
            SetParametersResult(successful=False, reason="read only"),
            ok,
            SetParametersResult(successful=False, reason="out of range"),
        ]
    )
    with pytest.raises(ValueError, match="a: read only;c: out of range"):
        utils.call_set_parameters_check_and_raise(
            node=MagicMock(),
            client=client,
            parameters=[Parameter(n, value=1) for n in "abc"],
        )
