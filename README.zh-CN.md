# Basalt ROS2

[English](README.md) | [中文](README.zh-CN.md)

本项目是 [Basalt](https://github.com/VladyslavUsenko/basalt) 的 ROS2 Humble 移植版本。

未修改 Basalt 原生的 VIO/VO 算法、标定方法、优化流程和建图框架，仅完成构建系统、依赖和 ROS2 数据输入适配。

## 主要修改

- 增加 `ament_cmake`、`colcon` 和 `ros2 run` 支持。
- 将 ROS1 bag 输入替换为 ROS2 `rosbag2`。
- 支持 SQLite3（DB3）和 MCAP 数据包。
- 仅使用 ROS2 官方 `sensor_msgs` 和 `geometry_msgs`。
- 支持灰度 `Image`、`CompressedImage`、IMU 和可选位姿真值输入。
- 优先使用 Ubuntu/ROS2 APT 依赖；`opengv` 和 `basalt-headers` 缺失时使用源码构建。
- 更新 ROS2 使用文档、校准脚本和 DB3/MCAP 回归测试。

当前版本面向离线 ROS2 数据包 VIO，不包含通用的实时 ROS2 相机/IMU Topic wrapper。

许可证沿用原项目 BSD-3-Clause。
