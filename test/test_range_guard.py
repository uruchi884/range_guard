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

    def send_and_wait(distance, expected_x, *, invalid=False):
        received.clear()
        command = Twist()
        command.linear.x = 0.8
        command.angular.z = 0.2
        reading = Range()
        reading.min_range = 0.05
        reading.max_range = 5.0
        reading.range = distance
        if invalid:
            reading.range = math.inf
        deadline = time.monotonic() + 2.0
        inputs_seen = False
        while time.monotonic() < deadline:
            range_pub.publish(reading)
            command_pub.publish(command)
            executor.spin_once(timeout_sec=0.05)
            range_matches = (
                guard._range_received_at is not None
                and ((invalid and not guard._range_valid)
                     or (not invalid and guard._range_valid
                         and guard._latest_range == distance))
            )
            command_matches = guard._has_command and guard._latest_command.linear.x == 0.8
            if range_matches and command_matches and not inputs_seen:
                received.clear()
                inputs_seen = True
            if inputs_seen and received:
                actual = received[-1]
                if abs(actual.linear.x - expected_x) < 1e-6:
                    assert actual.angular.z == pytest.approx(0.2)
                    return
        pytest.fail(f'No safe command with linear.x={expected_x} was received')

    try:
        send_and_wait(2.0, 0.8)       # beyond slow distance: unchanged
        send_and_wait(0.625, 0.4)     # between thresholds: half speed
        send_and_wait(0.20, 0.0)      # inside stop distance: stop
        send_and_wait(1.0, 0.0, invalid=True)  # invalid sensor value: fail safe

        # A previously valid reading must also stop being trusted after timeout.
        reading = Range()
        reading.min_range = 0.05
        reading.max_range = 5.0
        reading.range = 2.0
        command = Twist()
        command.linear.x = 0.8
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            range_pub.publish(reading)
            command_pub.publish(command)
            executor.spin_once(timeout_sec=0.05)
            if guard._range_valid and guard._latest_range == 2.0 and guard._has_command:
                break
        received.clear()
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
            if received and received[-1].linear.x == 0.0:
                break
        assert received and received[-1].linear.x == 0.0
    finally:
        executor.remove_node(guard)
        executor.remove_node(client)
        guard.destroy_node()
        client.destroy_node()
        executor.shutdown()
        rclpy.shutdown()
