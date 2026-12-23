# -*- coding: utf-8 -*-

import pathlib
import threading

import pytest
import rclpy
from mavros_msgs.srv import WaypointSetCurrent
from rclpy.executors import SingleThreadedExecutor

from mavros import Client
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
    stopped = threading.Event()

    def spin_service():
        while not stopped.is_set() and rclpy.ok():
            executor.spin_once(timeout_sec=0.05)

    service_thread = threading.Thread(target=spin_service, daemon=True)
    service_thread.start()

    client = Client(
        node_name="test_waypoint_set_current_client",
        mavros_ns="/wp_setcur_test",
    )
    client_thread = client.start_spinner()
    try:
        cli = client.waypoint.cli_set_current
        assert cli.srv_name == "/wp_setcur_test/mission/set_current"
        response = cli.call(WaypointSetCurrent.Request(wp_seq=7), timeout_sec=5.0)
        assert response.success
        assert received == [7]
    finally:
        stopped.set()
        service_thread.join(2.0)
        rclpy.shutdown()
        client_thread.join(3.0)
        client.destroy_node()
        executor.remove_node(service_node)
        service_node.destroy_node()
        executor.shutdown()
