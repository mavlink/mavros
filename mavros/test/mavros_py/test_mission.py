# -*- coding: utf-8 -*-

import pathlib
import threading
from types import SimpleNamespace

import pytest
import rclpy
from click.testing import CliRunner
from mavros_msgs.srv import WaypointPush, WaypointSetCurrent
from rclpy.executors import SingleThreadedExecutor

from mavros import Client
from mavros.cmd import CliClient
from mavros.cmd.mission import load, setcur
from mavros.mission import QGroundControlWPL

# from mavros.mission import QGroundControlPlan


@pytest.mark.parametrize(
    "file_class,file_name,expected_mission_len,expected_fence_len,expected_rally_len",
    [
        (
            QGroundControlWPL,
            "CMAC-circuit.txt",
            8,
            0,
            0,
        ),
        # ( # XXX TODO(vooon): implement me!
        #     QGroundControlPlan,
        #     "simple.plan",
        #     0,
        #     0,
        #     0,
        # ),
    ],
)
def test_PlanFile_load(
    file_class, file_name, expected_mission_len, expected_fence_len, expected_rally_len
):
    file_path = pathlib.Path(__file__).parent / "testdata" / file_name

    with file_path.open() as file_:
        pf = file_class().load(file_)

    assert expected_mission_len == len(pf.mission or [])
    assert expected_fence_len == len(pf.fence or [])
    assert expected_rally_len == len(pf.rally or [])


class _FakeCliClient(CliClient):
    def __init__(self):
        self.verbose = False


def _cli_output(result):
    output = result.output
    try:
        output += result.stderr or ""
    except ValueError:
        pass
    return output


def test_waypoint_cli_set_current():
    rclpy.init(args=[])
    service_node = rclpy.create_node("test_waypoint_set_current_service")
    executor = SingleThreadedExecutor()
    executor.add_node(service_node)
    received = []

    def handler(request, response):
        received.append(request.wp_seq)
        response.success = True
        return response

    service_node.create_service(
        WaypointSetCurrent, "/wp_setcur_test/mission/set_current", handler
    )
    client = Client(
        node_name="test_waypoint_set_current_client",
        mavros_ns="/wp_setcur_test",
    )
    executor.add_node(client)
    stopped = threading.Event()

    def spin():
        while not stopped.is_set() and rclpy.ok():
            executor.spin_once(timeout_sec=0.05)

    spin_thread = threading.Thread(target=spin, daemon=True)
    spin_thread.start()
    try:
        cli = client.waypoint.cli_set_current
        assert cli.srv_name == "/wp_setcur_test/mission/set_current"
        future = cli.call_async(WaypointSetCurrent.Request(wp_seq=7))
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        assert done.wait(5.0), "set_current service call timed out"
        response = future.result()
        assert response.success
        assert received == [7]
    finally:
        stopped.set()
        spin_thread.join(2.0)
        executor.remove_node(client)
        client.destroy_node()
        executor.remove_node(service_node)
        service_node.destroy_node()
        executor.shutdown()
        rclpy.shutdown()


def test_waypoint_cli_set_current_rejected():
    response = WaypointSetCurrent.Response(success=False)
    client = _FakeCliClient()
    client.waypoint = SimpleNamespace(
        cli_set_current=SimpleNamespace(call=lambda req: response)
    )

    result = CliRunner().invoke(setcur, ["7"], obj=client)

    assert result.exit_code == 1
    assert "Request failed. Check mavros logs" in _cli_output(result)


def test_waypoint_cli_load_rejected():
    response = WaypointPush.Response(success=False)
    client = _FakeCliClient()
    client.waypoint = SimpleNamespace(
        cli_push=SimpleNamespace(call=lambda req: response)
    )
    client.geofence = None
    client.rallypoint = None
    mission = pathlib.Path(__file__).parent / "testdata" / "CMAC-circuit.txt"

    result = CliRunner().invoke(load, [str(mission)], obj=client)

    assert result.exit_code == 1
    assert "Request failed. Check mavros logs" in _cli_output(result)
