#!/usr/bin/env python3
#
# BSD 3-Clause License
#
# This file is part of the Basalt project.
# https://gitlab.com/VladyslavUsenko/basalt.git
#
# Copyright (c) 2019-2021, Vladyslav Usenko and Nikolaus Demmel.
# All rights reserved.
#

import argparse
import os


def stamp_to_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def main():
    parser = argparse.ArgumentParser(
        description="Record ROS 2 motion-capture TransformStamped messages."
    )
    parser.add_argument(
        "-d", "--dataset-path", required=True, help="Path to store data.csv"
    )
    parser.add_argument(
        "--topic",
        default="/vrpn_client/raw_transform",
        help="ROS 2 TransformStamped topic",
    )
    args = parser.parse_args()

    # Keep --help usable even when the ROS 2 environment is not sourced.
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from rclpy.node import Node

    class MocapRecorder(Node):
        def __init__(self, output):
            super().__init__("basalt_capture_mocap")
            self.output = output
            self.time_offset_ns = None
            self.subscription = self.create_subscription(
                TransformStamped, args.topic, self.callback, 10
            )

        def callback(self, data):
            stamp_ns = stamp_to_ns(data.header.stamp)
            if self.time_offset_ns is None:
                self.time_offset_ns = self.get_clock().now().nanoseconds - stamp_ns

            transform = data.transform
            self.output.write(
                "{},{},{},{},{},{},{},{}\n".format(
                    stamp_ns + self.time_offset_ns,
                    transform.translation.x,
                    transform.translation.y,
                    transform.translation.z,
                    transform.rotation.w,
                    transform.rotation.x,
                    transform.rotation.y,
                    transform.rotation.z,
                )
            )
            self.output.flush()

    os.makedirs(args.dataset_path, exist_ok=True)
    output_path = os.path.join(args.dataset_path, "data.csv")

    rclpy.init()
    try:
        with open(output_path, "w", encoding="utf-8") as output:
            output.write(
                "#timestamp [ns], p_RS_R_x [m], p_RS_R_y [m], "
                "p_RS_R_z [m], q_RS_w [], q_RS_x [], q_RS_y [], q_RS_z []\n"
            )
            node = MocapRecorder(output)
            try:
                rclpy.spin(node)
            finally:
                node.destroy_node()
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
