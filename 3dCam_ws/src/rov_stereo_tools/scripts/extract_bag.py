#!/usr/bin/env python3
"""Extract raw frames + IMU from a bag into timestamped files.

Output layout:
    <out>/
      left/<stamp_ns>.png
      right/<stamp_ns>.png
      camera_info_left.yaml    (first message)
      camera_info_right.yaml   (first message)
      imu.csv                  (stamp_ns, ax, ay, az, gx, gy, gz)
      mag.csv                  (stamp_ns, mx, my, mz)
      frames.csv               (stamp_ns, left_file, right_file)

Usage:
    extract_bag.py <bag_path> [-o OUT_DIR]
"""

import argparse
import csv
import os
import sys
from pathlib import Path

import cv2
import numpy as np
from cv_bridge import CvBridge
import rclpy.serialization as rser
import rosbag2_py
import yaml

from sensor_msgs.msg import Image, CameraInfo, Imu, MagneticField


IMAGE_TYPE       = 'sensor_msgs/msg/Image'
CAM_INFO_TYPE    = 'sensor_msgs/msg/CameraInfo'
IMU_TYPE         = 'sensor_msgs/msg/Imu'
MAG_TYPE         = 'sensor_msgs/msg/MagneticField'


def open_reader(bag_path: str):
    reader = rosbag2_py.SequentialReader()
    # Auto-detect storage id from metadata.yaml
    meta_path = Path(bag_path) / 'metadata.yaml'
    storage_id = 'mcap'
    if meta_path.exists():
        try:
            with open(meta_path) as f:
                meta = yaml.safe_load(f)
            storage_id = meta['rosbag2_bagfile_information'].get('storage_identifier', 'mcap')
        except Exception:
            pass
    storage_opts = rosbag2_py.StorageOptions(uri=bag_path, storage_id=storage_id)
    converter_opts = rosbag2_py.ConverterOptions('', '')
    reader.open(storage_opts, converter_opts)
    return reader


def camera_info_to_dict(msg: CameraInfo) -> dict:
    return {
        'image_width': msg.width,
        'image_height': msg.height,
        'distortion_model': msg.distortion_model,
        'K': list(msg.k),
        'D': list(msg.d),
        'R': list(msg.r),
        'P': list(msg.p),
        'frame_id': msg.header.frame_id,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag', help='path to rosbag2 directory')
    ap.add_argument('-o', '--out', default=None, help='output dir (default: <bag>_extracted)')
    ap.add_argument('--jpeg', action='store_true', help='save frames as JPEG (default PNG)')
    args = ap.parse_args()

    bag_path = args.bag.rstrip('/')
    out_dir = Path(args.out or f'{bag_path}_extracted')
    (out_dir / 'left').mkdir(parents=True, exist_ok=True)
    (out_dir / 'right').mkdir(parents=True, exist_ok=True)

    ext = 'jpg' if args.jpeg else 'png'
    bridge = CvBridge()

    reader = open_reader(bag_path)
    topics_types = {t.name: t.type for t in reader.get_all_topics_and_types()}

    imu_csv   = open(out_dir / 'imu.csv',    'w', newline='')
    mag_csv   = open(out_dir / 'mag.csv',    'w', newline='')
    frame_csv = open(out_dir / 'frames.csv', 'w', newline='')

    imu_w   = csv.writer(imu_csv);   imu_w.writerow(['stamp_ns', 'ax', 'ay', 'az', 'gx', 'gy', 'gz'])
    mag_w   = csv.writer(mag_csv);   mag_w.writerow(['stamp_ns', 'mx', 'my', 'mz'])
    frame_w = csv.writer(frame_csv); frame_w.writerow(['stamp_ns', 'side', 'file'])

    saved = {'left': 0, 'right': 0, 'imu': 0, 'mag': 0, 'info': 0}
    info_saved = {'left': False, 'right': False}

    while reader.has_next():
        topic, data, _recv_stamp = reader.read_next()
        msg_type = topics_types.get(topic)

        if msg_type == IMAGE_TYPE:
            msg = rser.deserialize_message(data, Image)
            stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            if 'left' in topic:
                side = 'left'
            elif 'right' in topic:
                side = 'right'
            else:
                continue
            img = bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            path = out_dir / side / f'{stamp_ns}.{ext}'
            cv2.imwrite(str(path), img)
            frame_w.writerow([stamp_ns, side, path.relative_to(out_dir)])
            saved[side] += 1

        elif msg_type == CAM_INFO_TYPE:
            side = 'left' if 'left' in topic else 'right' if 'right' in topic else None
            if side and not info_saved[side]:
                msg = rser.deserialize_message(data, CameraInfo)
                with open(out_dir / f'camera_info_{side}.yaml', 'w') as f:
                    yaml.safe_dump(camera_info_to_dict(msg), f, sort_keys=False)
                info_saved[side] = True
                saved['info'] += 1

        elif msg_type == IMU_TYPE:
            msg = rser.deserialize_message(data, Imu)
            stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            imu_w.writerow([
                stamp_ns,
                msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z,
                msg.angular_velocity.x,    msg.angular_velocity.y,    msg.angular_velocity.z,
            ])
            saved['imu'] += 1

        elif msg_type == MAG_TYPE:
            msg = rser.deserialize_message(data, MagneticField)
            stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            mag_w.writerow([
                stamp_ns,
                msg.magnetic_field.x, msg.magnetic_field.y, msg.magnetic_field.z,
            ])
            saved['mag'] += 1

    imu_csv.close()
    mag_csv.close()
    frame_csv.close()

    print(f"Extracted to {out_dir}:")
    for k, v in saved.items():
        print(f"  {k:<6}: {v}")


if __name__ == '__main__':
    sys.exit(main())
