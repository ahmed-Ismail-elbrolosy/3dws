#!/usr/bin/env python3
"""Trigger the postproc ExportCloud service from the CLI."""
import argparse
import sys

import rclpy
from rclpy.node import Node
from rov_stereo_interfaces.srv import ExportCloud


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--path', required=True, help='output PLY or PCD path')
    ap.add_argument('--format', default='ply', choices=['ply', 'pcd'])
    args = ap.parse_args()

    rclpy.init()
    node = Node('export_cloud_client')
    cli = node.create_client(ExportCloud, '/rov/stereo/postproc/export_cloud')
    if not cli.wait_for_service(timeout_sec=5.0):
        print('service /rov/stereo/postproc/export_cloud unavailable')
        sys.exit(2)

    req = ExportCloud.Request()
    req.output_path = args.path
    req.format = args.format

    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=30.0)
    if not fut.done():
        print('service call timed out')
        sys.exit(3)

    res = fut.result()
    print(f'success={res.success} path={res.file_path} message={res.message}')
    rclpy.shutdown()
    sys.exit(0 if res.success else 1)


if __name__ == '__main__':
    main()
