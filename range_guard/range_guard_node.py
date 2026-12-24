# Copyright (c) 2026 Hayashi Masayuki
# SPDX-License-Identifier: BSD-3-Clause
"""Fail-safe forward velocity limiter driven by a ROS 2 range topic."""

import copy
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Range


def speed_scale(distance: float, stop_distance: float, slow_distance: float) -> float:
    """Return a linear scale from 0 at stop_distance to 1 at slow_distance."""
    if not all(math.isfinite(value) for value in (distance, stop_distance, slow_distance)):
        return 0.0
    if stop_distance <= 0.0 or slow_distance <= stop_distance:
        raise ValueError('slow_distance must be greater than stop_distance > 0')
    return max(0.0, min(1.0, (distance - stop_distance) / (slow_distance - stop_distance)))


class RangeGuard(Node):
    """Publish a safe Twist based on the latest command and front range reading."""

    def __init__(self) -> None:
        super().__init__('range_guard')
        self.declare_parameter('stop_distance', 0.25)
        self.declare_parameter('slow_distance', 1.00)
        self.declare_parameter('sensor_timeout', 0.50)

        self.stop_distance = float(self.get_parameter('stop_distance').value)
        self.slow_distance = float(self.get_parameter('slow_distance').value)
        self.sensor_timeout = float(self.get_parameter('sensor_timeout').value)
        if self.stop_distance <= 0.0 or self.slow_distance <= self.stop_distance:
            raise ValueError('slow_distance must be greater than stop_distance > 0')
        if self.sensor_timeout <= 0.0:
            raise ValueError('sensor_timeout must be greater than 0')

        self._latest_command = Twist()
        self._has_command = False
        self._latest_range = None
        self._range_received_at = None
        self._range_valid = False

        self.create_subscription(Twist, '/cmd_vel', self._command_callback, 10)
        self.create_subscription(Range, '/range', self._range_callback, 10)
        self._publisher = self.create_publisher(Twist, '/cmd_vel_safe', 10)
        self.create_timer(0.05, self._publish_safe_command)

    def _command_callback(self, message: Twist) -> None:
        self._latest_command = copy.deepcopy(message)
        self._has_command = True

    def _range_callback(self, message: Range) -> None:
        self._range_received_at = self.get_clock().now()
        distance = float(message.range)
        valid = math.isfinite(distance) and distance > 0.0
        if math.isfinite(float(message.min_range)):
            valid = valid and distance >= float(message.min_range)
        if math.isfinite(float(message.max_range)):
            valid = valid and distance <= float(message.max_range)
        self._range_valid = valid
        self._latest_range = distance if valid else None

    def _publish_safe_command(self) -> None:
        output = Twist()
        sensor_is_fresh = False
        if self._range_received_at is not None:
            age = (self.get_clock().now() - self._range_received_at).nanoseconds / 1e9
            sensor_is_fresh = 0.0 <= age <= self.sensor_timeout

        if self._has_command and sensor_is_fresh and self._range_valid:
            output = copy.deepcopy(self._latest_command)
            if output.linear.x > 0.0:
                scale = speed_scale(
                    self._latest_range, self.stop_distance, self.slow_distance
                )
                output.linear.x *= scale
        self._publisher.publish(output)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RangeGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
