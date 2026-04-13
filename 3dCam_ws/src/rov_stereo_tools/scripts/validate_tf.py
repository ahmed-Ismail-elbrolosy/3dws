#!/usr/bin/env python3
"""Validate the ROV stereo TF tree: required frames exist and resolve to root.

Exit codes:
  0 = all expected frames reachable from rov_base_link
  1 = missing frame / disconnected tree
"""
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from tf2_ros import Buffer, TransformListener, LookupException, ExtrapolationException


EXPECTED = [
    ('rov_base_link', 'rov_stereo_link'),
    ('rov_stereo_link', 'rov_left_optical_frame'),
    ('rov_stereo_link', 'rov_right_optical_frame'),
    ('rov_base_link', 'rov_imu_link'),
]


def main():
    rclpy.init()
    node = Node('tf_validator')
    buf = Buffer()
    TransformListener(buf, node)

    deadline = time.time() + 5.0
    while time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)

    bad = []
    for parent, child in EXPECTED:
        try:
            buf.lookup_transform(parent, child, rclpy.time.Time(),
                                 timeout=Duration(seconds=1.0))
            print(f"OK   {parent} -> {child}")
        except (LookupException, ExtrapolationException) as e:
            print(f"FAIL {parent} -> {child}: {e}")
            bad.append((parent, child))

    rclpy.shutdown()
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
