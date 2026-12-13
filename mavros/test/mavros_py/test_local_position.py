# -*- coding: utf-8 -*-

import rclpy

from mavros import Client


def test_odometry_subscription_topics():
    rclpy.init(args=[])
    client = Client(mavros_ns="/robot1/mavros")
    try:
        local_odom = client.local_position.subscribe_odom(lambda msg: None)
        global_odom = client.global_position.subscribe_odom(lambda msg: None)

        assert local_odom.topic_name == "/robot1/mavros/local_position/odom"
        assert global_odom.topic_name == "/robot1/mavros/global_position/local"
    finally:
        client.destroy_node()
        rclpy.shutdown()
