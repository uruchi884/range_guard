# range_guard

`range_guard` is a ROS 2 package that limits a robot's forward velocity using a range sensor. It is intended as a simple protective layer between a motion controller and a mobile robot's velocity input.

## Features

- Keeps the requested forward speed when the measured distance is at or beyond the slow distance.
- Linearly reduces forward speed between the slow distance and stop distance.
- Stops forward motion when an obstacle is at or inside the stop distance.
- Publishes zero velocity if no valid range reading has arrived, the reading is invalid, or the reading is older than the sensor timeout.
- Preserves angular velocity and reverse velocity. This node only limits positive `linear.x`; it is not a complete collision-avoidance system.

## Requirements

The package is tested with the following environment:

- Ubuntu 24.04 (Noble)
- ROS 2 Jazzy Jalisco
- Python 3.12 (the system Python supplied by Ubuntu 24.04)
- `rclpy`, `geometry_msgs`, and `sensor_msgs` from the ROS 2 Jazzy installation
- `colcon` and `ament_pytest` for building and testing

No additional pip packages are required at runtime.

## Build

Create a workspace and place this package in its `src` directory:

```bash
$ mkdir -p ~/ros2_ws/src
$ cd ~/ros2_ws/src
$ git clone https://github.com/uruchi884/range_guard.git
$ cd ~/ros2_ws
$ source /opt/ros/jazzy/setup.bash
$ rosdep install --from-paths src --ignore-src -r -y
$ colcon build --packages-select range_guard
$ source install/setup.bash
```

## Run

Start the node:

```bash
$ ros2 run range_guard range_guard
```

The node uses these topics:

| Topic | Direction | Message type | Purpose |
|---|---|---|---|
| `/cmd_vel` | Subscribe | `geometry_msgs/msg/Twist` | Requested robot velocity |
| `/range` | Subscribe | `sensor_msgs/msg/Range` | Front range sensor measurement |
| `/cmd_vel_safe` | Publish | `geometry_msgs/msg/Twist` | Velocity after forward-speed limiting |

The node publishes at 20 Hz. Before a valid and fresh range reading and a velocity command are received, it publishes a zero velocity.

### Parameters

| Parameter | Default | Description |
|---|---:|---|
| `stop_distance` | `0.25` | Distance in metres at which forward speed becomes zero |
| `slow_distance` | `1.00` | Distance in metres at which the requested forward speed is unchanged |
| `sensor_timeout` | `0.50` | Maximum age in seconds of a range reading |

Example with custom distances:

```bash
$ ros2 run range_guard range_guard --ros-args -p stop_distance:=0.20 -p slow_distance:=0.80
```

### Example input

In another terminal, publish a velocity command and a range reading:

```bash
$ source /opt/ros/jazzy/setup.bash
$ ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}, angular: {z: 0.0}}"
$ ros2 topic pub --once /range sensor_msgs/msg/Range "{radiation_type: 0, field_of_view: 0.5, min_range: 0.05, max_range: 5.0, range: 0.6}"
```

Inspect the output:

```bash
$ ros2 topic echo /cmd_vel_safe
```

With the default thresholds, a distance of `0.6 m` scales a requested forward speed by `(0.6 - 0.25) / (1.00 - 0.25)`, so `0.5 m/s` becomes approximately `0.233 m/s`.

## Test

Run the package tests from the workspace root:

```bash
$ source /opt/ros/jazzy/setup.bash
$ colcon test --packages-select range_guard --event-handlers console_direct+
$ colcon test-result --verbose
```

The tests cover speed-scaling boundaries, invalid values, and actual ROS 2 topic communication through `/cmd_vel`, `/range`, and `/cmd_vel_safe`.

GitHub Actions runs the same build and test commands on Ubuntu 24.04 with ROS 2 Jazzy.

## License

This package is released under the BSD 3-Clause License. See [LICENSE](LICENSE).

## Author

Copyright (c) 2026 Hayashi Masayuki.
