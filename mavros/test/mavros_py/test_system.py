# -*- coding: utf-8 -*-

import multiprocessing
import os
import threading
import time
from contextlib import contextmanager
from unittest.mock import MagicMock, patch

import pytest
import rclpy
from mavros_msgs.msg import State
from rclpy.executors import SingleThreadedExecutor

from mavros.base import STATE_QOS

STATE_TOPIC = "/mavros/state"


class Graph:
    """Publish and probe in a private context; clients run as separate processes."""

    def __init__(self):
        self.context = rclpy.Context()
        rclpy.init(args=[], context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.nodes = []

    def node(self, name):
        node = rclpy.create_node(name, context=self.context)
        self.executor.add_node(node)
        self.nodes.append(node)
        return node

    def spin_until(self, predicate, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return True
            self.executor.spin_once(timeout_sec=0.05)
        return predicate()

    def close(self):
        for node in self.nodes:
            self.executor.remove_node(node)
            node.destroy_node()
        self.executor.shutdown()
        rclpy.shutdown(context=self.context)


class StatePublisher:
    """Stand-in for sys_status: publishes State like the real plugin does."""

    def __init__(self, graph, name):
        self.graph = graph
        self.node = graph.node(name)
        self.publisher = self.node.create_publisher(State, STATE_TOPIC, STATE_QOS)
        self.seen = []
        self.node.create_subscription(
            State, STATE_TOPIC, lambda msg: self.seen.append(msg.connected), STATE_QOS
        )

    def wait_for_subscribers(self, count=1):
        # Exclude the publisher's own probe from the requested count.
        assert self.graph.spin_until(
            lambda: self.publisher.get_subscription_count() >= count + 1, 5.0
        ), "waiter subscription did not match"

    def publish(self, connected):
        msg = State()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.connected = connected
        self.publisher.publish(msg)


class Heartbeat(threading.Thread):
    """Keep publishing connected=True, like a live FCU heartbeat."""

    def __init__(self, publisher):
        super().__init__(daemon=True)
        self.publisher = publisher
        self.stopped = threading.Event()

    def run(self):
        while not self.stopped.is_set():
            self.publisher.publish(True)
            self.stopped.wait(0.1)

    def stop(self):
        self.stopped.set()
        self.join(2.0)


@pytest.fixture
def graph(monkeypatch):
    if "ROS_DOMAIN_ID" not in os.environ:
        monkeypatch.setenv("ROS_DOMAIN_ID", str(50 + os.getpid() % 150))
    g = Graph()
    yield g
    g.close()


def _record_wait(events, wait, timeout):
    started = time.monotonic()
    result = wait(timeout)
    assert isinstance(result, bool)
    if result is False:
        assert time.monotonic() - started >= timeout
    events.put(("wait", result))
    return result


def _check_history(system):
    seen = []
    disconnected = threading.Event()

    def probe(msg):
        seen.append(msg.connected)
        if not msg.connected:
            disconnected.set()

    system.subscribe_state(probe)
    assert disconnected.wait(5.0)
    assert seen == [True, False]


def _wait_client(events, timeout, observe=False, check_history=False):
    import mavros

    rclpy.init(args=[])
    client = mavros.Client()
    thread = client.start_spinner()
    try:
        system = client.system
        if check_history:
            _check_history(system)

        if observe:
            subscribe = system.subscribe_state
            connected = threading.Event()

            def observe_subscription(callback, *args, **kwargs):
                def handler(msg):
                    events.put(("state", msg.connected))
                    callback(msg)
                    if msg.connected:
                        connected.set()

                return subscribe(handler, *args, **kwargs)

            system.subscribe_state = observe_subscription

        result = _record_wait(events, system.wait_fcu_connection, timeout)
        if observe and not result:
            # Keep the original subscription alive for the post-timeout heartbeat.
            assert connected.wait(5.0)
    finally:
        rclpy.shutdown()
        thread.join(3)
        client.destroy_node()


def _cli_client(events, seconds):
    from mavros.cmd import cli
    from mavros.system import SystemPlugin

    wait = SystemPlugin.wait_fcu_connection

    def record_wait(system, timeout):
        assert timeout == seconds
        return _record_wait(events, lambda t: wait(system, t), timeout)

    def checker(**kwargs):
        events.put(("checkid", kwargs["watch_time"]))
        return MagicMock()

    # Exercise Click dispatch and the real wait without requiring a UAS parameter service.
    with patch.object(SystemPlugin, "wait_fcu_connection", record_wait), patch(
        "mavros.cmd.checkid.Checker", side_effect=checker
    ):
        cli.main(
            ["--wait-fcu", str(seconds), "checkid", "--watch-time", "0.1"],
            standalone_mode=False,
        )


@contextmanager
def _waiter(timeout, target=_wait_client, **kwargs):
    # Spawn a fresh ROS context and report callbacks and returns in execution order.
    ctx = multiprocessing.get_context("spawn")
    events = ctx.Queue()
    proc = ctx.Process(target=target, args=(events, timeout), kwargs=kwargs)
    proc.start()
    try:
        yield events
        proc.join(5.0)
        assert proc.exitcode == 0
    finally:
        if proc.is_alive():
            proc.kill()
        proc.join()
        events.close()


def test_wait_fcu_connection_times_out_without_connection(graph):
    publisher = StatePublisher(graph, "test_wait_fcu_cold_pub")
    with _waiter(0.5, observe=True) as events:
        publisher.wait_for_subscribers()
        assert events.get(timeout=10) == ("wait", False)
        publisher.publish(True)
        assert events.get(timeout=5) == ("state", True)


def test_wait_fcu_connection_succeeds_while_connected(graph):
    publisher = StatePublisher(graph, "test_wait_fcu_online_pub")
    heartbeat = Heartbeat(publisher)
    heartbeat.start()
    try:
        assert graph.spin_until(lambda: True in publisher.seen, 5.0)
        with _waiter(3.0) as events:
            assert events.get(timeout=10) == ("wait", True)
    finally:
        heartbeat.stop()


@pytest.fixture
def disconnected(graph):
    publisher = StatePublisher(graph, "test_wait_fcu_stale_pub")
    publisher.publish(True)
    publisher.publish(False)
    assert graph.spin_until(lambda: publisher.seen == [True, False], 5.0)
    return publisher


def test_wait_fcu_connection_ignores_retained_connected_state(disconnected):
    with _waiter(1.0, check_history=True) as events:
        disconnected.wait_for_subscribers(2)  # Default subscriber and waiter.
        assert events.get(timeout=10) == ("wait", False)


def test_wait_fcu_connection_waits_for_new_connection(disconnected):
    with _waiter(5.0, observe=True) as events:
        disconnected.wait_for_subscribers()
        disconnected.publish(False)
        assert events.get(timeout=5) == ("state", False)
        disconnected.publish(True)
        assert events.get(timeout=5) == ("state", True)
        assert events.get(timeout=5) == ("wait", True)


def test_wait_fcu_cli_runs_checkid_after_timeout(disconnected):
    with _waiter(1.0, target=_cli_client) as events:
        disconnected.wait_for_subscribers()
        assert events.get(timeout=10) == ("wait", False)
        assert events.get(timeout=5) == ("checkid", 0.1)
