# Copyright (c) 2026 Hayashi Masayuki
# SPDX-License-Identifier: BSD-3-Clause
import math
import time

import pytest
import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Range

from range_guard.range_guard_node import RangeGuard, speed_scale


def test_speed_scale_boundaries():
    assert speed_scale(0.25, 0.25, 1.0) == 0.0
    assert speed_scale(0.625, 0.25, 1.0) == pytest.approx(0.5)
    assert speed_scale(1.0, 0.25, 1.0) == 1.0
    assert speed_scale(2.0, 0.25, 1.0) == 1.0
    assert speed_scale(float('nan'), 0.25, 1.0) == 0.0


def test_invalid_parameters():
    with pytest.raises(ValueError):
        speed_scale(0.5, 1.0, 0.5)


def test_ros_topics_limit_speed_and_fail_safe():
    rclpy.init()
    guard = RangeGuard()
    client = Node('range_guard_test_client')
    executor = SingleThreadedExecutor()
    executor.add_node(guard)
    executor.add_node(client)
    command_pub = client.create_publisher(Twist, '/cmd_vel', 10)
    range_pub = client.create_publisher(Range, '/range', 10)
    received = []
    client.create_subscription(Twist, '/cmd_vel_safe', received.append, 10)

    try:
        # Wait for DDS discovery before sending test messages. Without this,
        # the first messages can be published before subscriptions match.
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.1)
            if (
                command_pub.get_subscription_count() > 0
                and range_pub.get_subscription_count() > 0
                and client.count_publishers('/cmd_vel_safe') > 0
            ):
                break
        else:
            pytest.fail(
                'ROS 2 topic discovery timed out: '
                f'/cmd_vel subscribers={command_pub.get_subscription_count()}, '
                f'/range subscribers={range_pub.get_subscription_count()}, '
                f'/cmd_vel_safe publishers={client.count_publishers("/cmd_vel_safe")}'
            )

        def send_and_check(distance, expected_x, *, invalid=False):
            received.clear()
            command = Twist()
            command.linear.x = 0.8
            command.angular.z = 0.2
            reading = Range()
            reading.min_range = 0.05
            reading.max_range = 5.0
            reading.range = math.inf if invalid else distance

            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline:
                command_pub.publish(command)
                range_pub.publish(reading)
                executor.spin_once(timeout_sec=0.05)
                range_matches = (
                    guard._range_received_at is not None
                    and ((invalid and not guard._range_valid)
                         or (not invalid and guard._range_valid
                             and guard._latest_range == pytest.approx(distance)))
                )
                command_matches = (
                    guard._has_command
                    and guard._latest_command.linear.x == 0.8
                )
                if range_matches and command_matches:
                    break
            else:
                pytest.fail('Input topics were not received by range_guard')

            guard._publish_safe_command()
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.05)
                for actual in received:
                    if abs(actual.linear.x - expected_x) < 1e-6:
                        expected_angular = 0.0 if invalid else 0.2
                        assert actual.angular.z == pytest.approx(expected_angular)
                        return
            pytest.fail(f'No safe command with linear.x={expected_x} was received')

        send_and_check(2.0, 0.8)
        send_and_check(0.625, 0.4)
        send_and_check(0.20, 0.0)
        send_and_check(1.0, 0.0, invalid=True)

        # A previously valid reading must stop being trusted after timeout.
        received.clear()
        reading = Range()
        reading.min_range = 0.05
        reading.max_range = 5.0
        reading.range = 2.0
        command = Twist()
        command.linear.x = 0.8
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            range_pub.publish(reading)
            command_pub.publish(command)
            executor.spin_once(timeout_sec=0.05)
            if guard._range_valid and guard._latest_range == 2.0 and guard._has_command:
                break
        else:
            pytest.fail('Valid input topics were not received before timeout test')

        time.sleep(guard.sensor_timeout + 0.1)
        guard._publish_safe_command()
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
            if any(message.linear.x == 0.0 for message in received):
                break
        assert any(message.linear.x == 0.0 for message in received)
    finally:
        executor.remove_node(guard)
        executor.remove_node(client)
        guard.destroy_node()
        client.destroy_node()
        executor.shutdown()
        rclpy.shutdown()
