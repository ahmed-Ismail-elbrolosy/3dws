#!/usr/bin/env python3
"""Capture stereo pairs from /rov/stereo/{left,right}/image_raw, run
OpenCV stereoCalibrate, emit CameraInfo YAMLs.

Usage:
    ros2 run rov_stereo_tools calibrate_stereo.py \
        --pattern 9x6 --square 0.025 \
        --pairs 40 \
        --out src/rov_stereo_camera/config/calibration/

Press SPACE in the preview window to capture a pair; ESC to finish early.
"""
import argparse
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from cv_bridge import CvBridge
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image


class Collector(Node):
    def __init__(self, pattern, square):
        super().__init__('stereo_calibrator')
        self.pattern = pattern
        self.square = square
        self.bridge = CvBridge()
        self.pairs = []
        self.latest = None

        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        left = Subscriber(self, Image, '/rov/stereo/left/image_raw', qos_profile=qos)
        right = Subscriber(self, Image, '/rov/stereo/right/image_raw', qos_profile=qos)
        self.sync = ApproximateTimeSynchronizer([left, right], 5, 0.05)
        self.sync.registerCallback(self._cb)

    def _cb(self, lmsg, rmsg):
        l = self.bridge.imgmsg_to_cv2(lmsg, 'bgr8')
        r = self.bridge.imgmsg_to_cv2(rmsg, 'bgr8')
        self.latest = (l, r)

    def try_capture(self):
        if self.latest is None:
            return False, "no frame yet"
        l, r = self.latest
        lg = cv2.cvtColor(l, cv2.COLOR_BGR2GRAY)
        rg = cv2.cvtColor(r, cv2.COLOR_BGR2GRAY)
        ok_l, c_l = cv2.findChessboardCorners(lg, self.pattern, None)
        ok_r, c_r = cv2.findChessboardCorners(rg, self.pattern, None)
        if not (ok_l and ok_r):
            return False, "pattern not detected in both"
        crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-3)
        c_l = cv2.cornerSubPix(lg, c_l, (11, 11), (-1, -1), crit)
        c_r = cv2.cornerSubPix(rg, c_r, (11, 11), (-1, -1), crit)
        self.pairs.append((c_l, c_r, lg.shape[::-1]))
        return True, f"captured #{len(self.pairs)}"


def object_points(pattern, square):
    pts = np.zeros((pattern[0] * pattern[1], 3), np.float32)
    pts[:, :2] = np.mgrid[0:pattern[0], 0:pattern[1]].T.reshape(-1, 2) * square
    return pts


def write_yaml(path, w, h, name, K, D, R, P):
    doc = {
        'image_width': int(w), 'image_height': int(h), 'camera_name': name,
        'camera_matrix': {'rows': 3, 'cols': 3, 'data': K.flatten().tolist()},
        'distortion_model': 'plumb_bob',
        'distortion_coefficients': {'rows': 1, 'cols': 5, 'data': D.flatten().tolist()},
        'rectification_matrix': {'rows': 3, 'cols': 3, 'data': R.flatten().tolist()},
        'projection_matrix': {'rows': 3, 'cols': 4, 'data': P.flatten().tolist()},
    }
    Path(path).write_text(yaml.safe_dump(doc, sort_keys=False))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pattern', default='9x6', help='inner corner count, cols x rows')
    ap.add_argument('--square', type=float, default=0.025, help='square size [m]')
    ap.add_argument('--pairs', type=int, default=40, help='max pairs to capture')
    ap.add_argument('--out', default='.', help='output directory')
    args = ap.parse_args()

    cols, rows = [int(x) for x in args.pattern.lower().split('x')]
    pattern = (cols, rows)

    rclpy.init()
    c = Collector(pattern, args.square)
    cv2.namedWindow('calibration', cv2.WINDOW_NORMAL)

    print("SPACE = capture, ESC = stop and solve")
    try:
        while len(c.pairs) < args.pairs:
            rclpy.spin_once(c, timeout_sec=0.05)
            if c.latest is None:
                continue
            preview = np.hstack(c.latest)
            cv2.putText(preview, f"pairs: {len(c.pairs)}/{args.pairs}",
                        (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 2)
            cv2.imshow('calibration', preview)
            k = cv2.waitKey(1) & 0xFF
            if k == 27:
                break
            if k == ord(' '):
                ok, msg = c.try_capture()
                print(msg)
    finally:
        cv2.destroyAllWindows()

    if len(c.pairs) < 10:
        print(f"Not enough pairs ({len(c.pairs)}); need >= 10.")
        sys.exit(2)

    obj = object_points(pattern, args.square)
    obj_pts = [obj] * len(c.pairs)
    img_l = [p[0] for p in c.pairs]
    img_r = [p[1] for p in c.pairs]
    size = c.pairs[0][2]

    flags = cv2.CALIB_FIX_INTRINSIC | cv2.CALIB_ZERO_TANGENT_DIST
    # First calibrate each individually, then refine stereo
    _, K1, D1, _, _ = cv2.calibrateCamera(obj_pts, img_l, size, None, None)
    _, K2, D2, _, _ = cv2.calibrateCamera(obj_pts, img_r, size, None, None)
    rms, K1, D1, K2, D2, R, T, _, _ = cv2.stereoCalibrate(
        obj_pts, img_l, img_r, K1, D1, K2, D2, size,
        flags=cv2.CALIB_FIX_INTRINSIC)
    R1, R2, P1, P2, Q, _, _ = cv2.stereoRectify(K1, D1, K2, D2, size, R, T,
                                                 alpha=0)
    print(f"stereoCalibrate RMS = {rms:.3f} px (target < 0.5)")
    print(f"baseline = {np.linalg.norm(T) * 1000:.1f} mm")

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    write_yaml(out / 'left_hd720.yaml',  size[0], size[1], 'left',  K1, D1, R1, P1)
    write_yaml(out / 'right_hd720.yaml', size[0], size[1], 'right', K2, D2, R2, P2)
    print(f"wrote {out}/left_hd720.yaml and right_hd720.yaml")

    rclpy.shutdown()


if __name__ == '__main__':
    main()
