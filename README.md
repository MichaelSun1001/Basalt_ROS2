# Basalt ROS2

[English](README.md) | [中文](README.zh-CN.md)

This repository is a ROS 2 Humble port of [Basalt](https://github.com/VladyslavUsenko/basalt).

The original VIO/VO algorithms, calibration methods, optimization pipeline, and mapping framework remain unchanged. The port is limited to the build system, dependencies, and ROS 2 data input.

## Changes

- Added `ament_cmake`, `colcon`, and `ros2 run` support.
- Replaced ROS 1 bag input with ROS 2 `rosbag2`.
- Added SQLite3 (DB3) and MCAP bag support.
- Uses standard ROS 2 `sensor_msgs` and `geometry_msgs` messages only.
- Supports grayscale `Image`, `CompressedImage`, IMU, and optional ground-truth pose input.
- Prefers Ubuntu/ROS 2 APT dependencies; `opengv` and `basalt-headers` are built from source when unavailable.
- Updated ROS 2 usage documentation, calibration scripts, and DB3/MCAP regression tests.

This version targets offline VIO from ROS 2 bags. It does not provide a general-purpose live ROS 2 camera/IMU topic wrapper.

Licensed under the original BSD-3-Clause license.
