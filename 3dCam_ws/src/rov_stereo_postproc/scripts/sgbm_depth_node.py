#!/usr/bin/env python3
"""StereoSGBM depth node with optional direct GStreamer capture."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image


MODE_MAP = {
    "sgbm": cv2.STEREO_SGBM_MODE_SGBM,
    "hh": cv2.STEREO_SGBM_MODE_HH,
    "sgbm_3way": cv2.STEREO_SGBM_MODE_SGBM_3WAY,
    "hh4": cv2.STEREO_SGBM_MODE_HH4,
}


@dataclass
class CalibData:
    width: int
    height: int
    distortion_model: str
    k: np.ndarray
    d: np.ndarray
    r: np.ndarray
    p: np.ndarray


class SgbmDepthNode(Node):
    def __init__(self) -> None:
        super().__init__("sgbm_depth_node")

        self.declare_parameter("use_gstream_capture", False)

        self.declare_parameter("left_input_topic", "/rov/stereo/left/image_raw")
        self.declare_parameter("right_input_topic", "/rov/stereo/right/image_raw")
        self.declare_parameter("left_info_input_topic", "/rov/stereo/left/camera_info")
        self.declare_parameter("right_info_input_topic", "/rov/stereo/right/camera_info")

        self.declare_parameter("left_rect_topic", "/rov/stereo/left/image_rect")
        self.declare_parameter("right_rect_topic", "/rov/stereo/right/image_rect")
        self.declare_parameter("left_info_rect_topic", "/rov/stereo/left/camera_info_rect")
        self.declare_parameter("right_info_rect_topic", "/rov/stereo/right/camera_info_rect")
        self.declare_parameter("disparity_topic", "/rov/stereo/sgbm/disparity")
        self.declare_parameter("disparity_color_topic", "/rov/stereo/disparity/colorized")
        self.declare_parameter("depth_topic", "/rov/stereo/depth")
        self.declare_parameter("depth_sgbm_topic", "/rov/stereo/sgbm/depth")

        self.declare_parameter("left_frame_id", "rov_left_optical_frame")
        self.declare_parameter("right_frame_id", "rov_right_optical_frame")

        self.declare_parameter("process_hz", 10.0)
        self.declare_parameter("min_disparity", 0)
        self.declare_parameter("num_disparities", 128)
        self.declare_parameter("block_size", 5)
        self.declare_parameter("p1", 10)
        self.declare_parameter("p2", 120)
        self.declare_parameter("disp12_max_diff", 1)
        self.declare_parameter("pre_filter_cap", 31)
        self.declare_parameter("uniqueness_ratio", 10)
        self.declare_parameter("speckle_window_size", 100)
        self.declare_parameter("speckle_range", 2)
        self.declare_parameter("mode", "sgbm_3way")

        self.declare_parameter("min_depth_m", 0.2)
        self.declare_parameter("max_depth_m", 12.0)
        self.declare_parameter("fallback_baseline_m", 0.12)
        self.declare_parameter("fallback_focal_px", 700.0)

        self.declare_parameter("device_path", "/dev/video0")
        self.declare_parameter("frame_width", 2560)
        self.declare_parameter("frame_height", 720)
        self.declare_parameter("fps", 30)
        self.declare_parameter("pipeline_override", "")
        self.declare_parameter("left_calibration_file", "")
        self.declare_parameter("right_calibration_file", "")
        self.declare_parameter("apply_clahe", True)
        self.declare_parameter("clahe_clip_limit", 2.0)
        self.declare_parameter("clahe_tile_size", 8)

        self.use_gstream_capture = bool(self.get_parameter("use_gstream_capture").value)
        self.left_input_topic = str(self.get_parameter("left_input_topic").value)
        self.right_input_topic = str(self.get_parameter("right_input_topic").value)
        self.left_info_input_topic = str(self.get_parameter("left_info_input_topic").value)
        self.right_info_input_topic = str(self.get_parameter("right_info_input_topic").value)

        self.left_rect_topic = str(self.get_parameter("left_rect_topic").value)
        self.right_rect_topic = str(self.get_parameter("right_rect_topic").value)
        self.left_info_rect_topic = str(self.get_parameter("left_info_rect_topic").value)
        self.right_info_rect_topic = str(self.get_parameter("right_info_rect_topic").value)
        self.disparity_topic = str(self.get_parameter("disparity_topic").value)
        self.disparity_color_topic = str(self.get_parameter("disparity_color_topic").value)
        self.depth_topic = str(self.get_parameter("depth_topic").value)
        self.depth_sgbm_topic = str(self.get_parameter("depth_sgbm_topic").value)

        self.left_frame_id = str(self.get_parameter("left_frame_id").value)
        self.right_frame_id = str(self.get_parameter("right_frame_id").value)

        self.process_hz = max(0.1, float(self.get_parameter("process_hz").value))
        self.min_disparity = int(self.get_parameter("min_disparity").value)
        self.min_depth_m = float(self.get_parameter("min_depth_m").value)
        self.max_depth_m = float(self.get_parameter("max_depth_m").value)
        self.fallback_baseline_m = float(self.get_parameter("fallback_baseline_m").value)
        self.fallback_focal_px = float(self.get_parameter("fallback_focal_px").value)

        if self.min_depth_m >= self.max_depth_m:
            self.get_logger().warn("min_depth_m >= max_depth_m, using 0.2..12.0")
            self.min_depth_m = 0.2
            self.max_depth_m = 12.0

        num_disparities = int(self.get_parameter("num_disparities").value)
        if num_disparities < 16:
            num_disparities = 16
        if num_disparities % 16 != 0:
            num_disparities = ((num_disparities // 16) + 1) * 16
        self.num_disparities = num_disparities

        block_size = int(self.get_parameter("block_size").value)
        if block_size < 3:
            block_size = 3
        if block_size % 2 == 0:
            block_size += 1
        self.block_size = block_size

        p1_base = int(self.get_parameter("p1").value)
        p2_base = int(self.get_parameter("p2").value)
        p1 = p1_base * self.block_size * self.block_size
        p2 = p2_base * self.block_size * self.block_size

        mode_name = str(self.get_parameter("mode").value).lower()
        if mode_name not in MODE_MAP:
            self.get_logger().warn(f"Unknown mode '{mode_name}', using sgbm_3way")
            mode_name = "sgbm_3way"

        self.matcher = cv2.StereoSGBM_create(
            minDisparity=self.min_disparity,
            numDisparities=self.num_disparities,
            blockSize=self.block_size,
            P1=p1,
            P2=p2,
            disp12MaxDiff=int(self.get_parameter("disp12_max_diff").value),
            preFilterCap=int(self.get_parameter("pre_filter_cap").value),
            uniquenessRatio=int(self.get_parameter("uniqueness_ratio").value),
            speckleWindowSize=int(self.get_parameter("speckle_window_size").value),
            speckleRange=int(self.get_parameter("speckle_range").value),
            mode=MODE_MAP[mode_name],
        )

        self.apply_clahe = bool(self.get_parameter("apply_clahe").value)
        clahe_tile = max(1, int(self.get_parameter("clahe_tile_size").value))
        clahe_clip = max(0.1, float(self.get_parameter("clahe_clip_limit").value))
        self.clahe = cv2.createCLAHE(clipLimit=clahe_clip, tileGridSize=(clahe_tile, clahe_tile))

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.left_rect_pub = self.create_publisher(Image, self.left_rect_topic, sensor_qos)
        self.right_rect_pub = self.create_publisher(Image, self.right_rect_topic, sensor_qos)
        self.left_info_rect_pub = self.create_publisher(CameraInfo, self.left_info_rect_topic, sensor_qos)
        self.right_info_rect_pub = self.create_publisher(CameraInfo, self.right_info_rect_topic, sensor_qos)
        self.disparity_pub = self.create_publisher(Image, self.disparity_topic, sensor_qos)
        self.disparity_color_pub = self.create_publisher(Image, self.disparity_color_topic, sensor_qos)
        self.depth_pub = self.create_publisher(Image, self.depth_topic, sensor_qos)
        self.depth_sgbm_pub = self.create_publisher(Image, self.depth_sgbm_topic, sensor_qos)

        self.left_msg: Image | None = None
        self.right_msg: Image | None = None
        self.left_info: CameraInfo | None = None
        self.right_info: CameraInfo | None = None

        self.map1_left = None
        self.map2_left = None
        self.map1_right = None
        self.map2_right = None
        self.fx = self.fallback_focal_px
        self.baseline = self.fallback_baseline_m
        self.left_ci_template: CameraInfo | None = None
        self.right_ci_template: CameraInfo | None = None
        self.capture = None

        self.last_stamp_ns = 0
        self.frame_count = 0
        self._last_warn_capture_fail = 0.0
        self._last_warn_encoding = 0.0

        if self.use_gstream_capture:
            self._init_gstream_capture_mode()
        else:
            self.create_subscription(Image, self.left_input_topic, self._cb_left, sensor_qos)
            self.create_subscription(Image, self.right_input_topic, self._cb_right, sensor_qos)
            self.create_subscription(CameraInfo, self.left_info_input_topic, self._cb_left_info, sensor_qos)
            self.create_subscription(CameraInfo, self.right_info_input_topic, self._cb_right_info, sensor_qos)
            self.get_logger().info(
                "SGBM topic mode: "
                f"{self.left_input_topic} + {self.right_input_topic} -> {self.depth_topic}"
            )

        self.create_timer(1.0 / self.process_hz, self._process)

    def destroy_node(self):
        if self.capture is not None:
            self.capture.release()
            self.capture = None
        return super().destroy_node()

    def _init_gstream_capture_mode(self) -> None:
        device_path = str(self.get_parameter("device_path").value)
        frame_width = int(self.get_parameter("frame_width").value)
        frame_height = int(self.get_parameter("frame_height").value)
        fps = int(self.get_parameter("fps").value)
        pipeline_override = str(self.get_parameter("pipeline_override").value)
        left_calib = str(self.get_parameter("left_calibration_file").value)
        right_calib = str(self.get_parameter("right_calibration_file").value)

        if not left_calib or not right_calib:
            raise RuntimeError("left_calibration_file/right_calibration_file required in gstream mode")

        left_data = self._load_calib(left_calib)
        right_data = self._load_calib(right_calib)
        self._init_maps_from_calib(left_data, right_data)

        if pipeline_override:
            pipeline = pipeline_override
        else:
            pipeline = (
                f"v4l2src device={device_path} io-mode=mmap do-timestamp=true ! "
                f"video/x-raw,format=YUY2,width={frame_width},height={frame_height},framerate={fps}/1 ! "
                "videoconvert n-threads=2 ! video/x-raw,format=BGR ! "
                "appsink drop=true max-buffers=1 sync=false"
            )

        self.capture = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
        if not self.capture.isOpened():
            raise RuntimeError("Failed to open GStreamer capture")

        self.get_logger().info(
            "SGBM direct GStreamer mode: "
            f"device={device_path}, output={self.depth_topic}, fps={fps}, half_res={left_data.width}x{left_data.height}"
        )

    def _cb_left(self, msg: Image) -> None:
        self.left_msg = msg

    def _cb_right(self, msg: Image) -> None:
        self.right_msg = msg

    def _cb_left_info(self, msg: CameraInfo) -> None:
        self.left_info = msg

    def _cb_right_info(self, msg: CameraInfo) -> None:
        self.right_info = msg

    def _process(self) -> None:
        if self.use_gstream_capture:
            data = self._grab_from_gstream()
        else:
            data = self._grab_from_topics()

        if data is None:
            return

        left_rect, right_rect, stamp_msg, left_ci, right_ci = data
        disparity_16 = self.matcher.compute(left_rect, right_rect)
        disparity = disparity_16.astype(np.float32) / 16.0

        depth = np.full(disparity.shape, np.nan, dtype=np.float32)
        valid = disparity > float(self.min_disparity)
        if self.fx > 0.0 and self.baseline > 0.0 and np.any(valid):
            depth[valid] = (self.fx * self.baseline) / disparity[valid]
            keep = np.isfinite(depth) & (depth >= self.min_depth_m) & (depth <= self.max_depth_m)
            depth[~keep] = np.nan

        left_ci.header.stamp = stamp_msg
        left_ci.header.frame_id = self.left_frame_id
        right_ci.header.stamp = stamp_msg
        right_ci.header.frame_id = self.right_frame_id

        self.left_rect_pub.publish(self._mono8_msg(left_rect, stamp_msg, self.left_frame_id))
        self.right_rect_pub.publish(self._mono8_msg(right_rect, stamp_msg, self.right_frame_id))
        self.left_info_rect_pub.publish(left_ci)
        self.right_info_rect_pub.publish(right_ci)

        self.disparity_pub.publish(self._float32_msg(disparity, stamp_msg, self.left_frame_id))
        self.depth_pub.publish(self._float32_msg(depth, stamp_msg, self.left_frame_id))
        self.depth_sgbm_pub.publish(self._float32_msg(depth, stamp_msg, self.left_frame_id))
        self.disparity_color_pub.publish(self._colorized_disparity_msg(disparity, stamp_msg, self.left_frame_id))

        self.frame_count += 1
        if self.frame_count % 60 == 1:
            valid_ratio = 100.0 * float(np.isfinite(depth).sum()) / float(depth.size)
            self.get_logger().info(
                f"SGBM frames={self.frame_count}, valid={valid_ratio:.1f}%, fx={self.fx:.1f}, b={self.baseline:.4f}"
            )

    def _grab_from_topics(self):
        left_msg = self.left_msg
        right_msg = self.right_msg
        left_info = self.left_info
        right_info = self.right_info

        if left_msg is None or right_msg is None or left_info is None or right_info is None:
            return None
        if left_msg.header.stamp != right_msg.header.stamp:
            return None

        stamp_ns = int(left_msg.header.stamp.sec) * 1_000_000_000 + int(left_msg.header.stamp.nanosec)
        if stamp_ns == self.last_stamp_ns:
            return None
        self.last_stamp_ns = stamp_ns

        left_gray = self._to_gray(left_msg)
        right_gray = self._to_gray(right_msg)
        if left_gray is None or right_gray is None:
            return None

        if self.map1_left is None:
            ok = self._init_maps_from_info(left_info, right_info)
            if not ok:
                return None

        left_rect = cv2.remap(left_gray, self.map1_left, self.map2_left, cv2.INTER_LINEAR)
        right_rect = cv2.remap(right_gray, self.map1_right, self.map2_right, cv2.INTER_LINEAR)

        if self.apply_clahe:
            left_rect = self.clahe.apply(left_rect)
            right_rect = self.clahe.apply(right_rect)

        left_ci = self._clone_camera_info(left_info)
        right_ci = self._clone_camera_info(right_info)
        left_ci.width = int(left_rect.shape[1])
        left_ci.height = int(left_rect.shape[0])
        right_ci.width = int(right_rect.shape[1])
        right_ci.height = int(right_rect.shape[0])
        return left_rect, right_rect, left_msg.header.stamp, left_ci, right_ci

    def _grab_from_gstream(self):
        if self.capture is None:
            return None
        ok, frame = self.capture.read()
        if not ok or frame is None:
            now = self.get_clock().now().nanoseconds * 1e-9
            if now - self._last_warn_capture_fail > 2.0:
                self.get_logger().warn("GStreamer frame read failed")
                self._last_warn_capture_fail = now
            return None

        h, w = frame.shape[:2]
        if w < 2:
            return None
        half = w // 2
        left_color = frame[:, :half, :]
        right_color = frame[:, half : 2 * half, :]

        left_gray = cv2.cvtColor(left_color, cv2.COLOR_BGR2GRAY)
        right_gray = cv2.cvtColor(right_color, cv2.COLOR_BGR2GRAY)
        if self.apply_clahe:
            left_gray = self.clahe.apply(left_gray)
            right_gray = self.clahe.apply(right_gray)

        left_rect = cv2.remap(left_gray, self.map1_left, self.map2_left, cv2.INTER_LINEAR)
        right_rect = cv2.remap(right_gray, self.map1_right, self.map2_right, cv2.INTER_LINEAR)

        now = self.get_clock().now().to_msg()
        left_ci = self._clone_camera_info(self.left_ci_template)
        right_ci = self._clone_camera_info(self.right_ci_template)
        return left_rect, right_rect, now, left_ci, right_ci

    def _init_maps_from_info(self, left_info: CameraInfo, right_info: CameraInfo) -> bool:
        if not left_info.k or not right_info.k:
            return False
        w = int(left_info.width)
        h = int(left_info.height)
        if w <= 0 or h <= 0:
            return False

        k_left = np.array(left_info.k, dtype=np.float64).reshape(3, 3)
        k_right = np.array(right_info.k, dtype=np.float64).reshape(3, 3)
        d_left = np.array(left_info.d, dtype=np.float64)
        d_right = np.array(right_info.d, dtype=np.float64)
        r_left = np.array(left_info.r, dtype=np.float64).reshape(3, 3)
        r_right = np.array(right_info.r, dtype=np.float64).reshape(3, 3)
        p_left = np.array(left_info.p, dtype=np.float64).reshape(3, 4)
        p_right = np.array(right_info.p, dtype=np.float64).reshape(3, 4)

        self.map1_left, self.map2_left = cv2.initUndistortRectifyMap(
            k_left, d_left, r_left, p_left[:, :3], (w, h), cv2.CV_32FC1
        )
        self.map1_right, self.map2_right = cv2.initUndistortRectifyMap(
            k_right, d_right, r_right, p_right[:, :3], (w, h), cv2.CV_32FC1
        )

        self.fx = float(p_left[0, 0]) if p_left[0, 0] != 0.0 else float(k_left[0, 0])
        tx = float(p_right[0, 3] / p_right[0, 0]) if p_right[0, 0] != 0.0 else 0.0
        self.baseline = abs(tx) if abs(tx) > 0.0 else self.fallback_baseline_m
        if self.fx <= 0.0:
            self.fx = self.fallback_focal_px
        return True

    def _init_maps_from_calib(self, left: CalibData, right: CalibData) -> None:
        size = (left.width, left.height)
        self.map1_left, self.map2_left = cv2.initUndistortRectifyMap(
            left.k, left.d, left.r, left.p[:, :3], size, cv2.CV_32FC1
        )
        self.map1_right, self.map2_right = cv2.initUndistortRectifyMap(
            right.k, right.d, right.r, right.p[:, :3], size, cv2.CV_32FC1
        )
        self.fx = float(left.p[0, 0]) if left.p[0, 0] != 0.0 else float(left.k[0, 0])
        tx = float(right.p[0, 3] / right.p[0, 0]) if right.p[0, 0] != 0.0 else 0.0
        self.baseline = abs(tx) if abs(tx) > 0.0 else self.fallback_baseline_m
        if self.fx <= 0.0:
            self.fx = self.fallback_focal_px

        self.left_ci_template = self._camera_info_from_calib(left, self.left_frame_id)
        self.right_ci_template = self._camera_info_from_calib(right, self.right_frame_id)

    def _load_calib(self, path_str: str) -> CalibData:
        path = Path(path_str).expanduser()
        with path.open("r", encoding="utf-8") as f:
            data = yaml.safe_load(f)

        width = int(data["image_width"])
        height = int(data["image_height"])
        distortion_model = str(data.get("distortion_model", "plumb_bob"))
        k = np.array(data["camera_matrix"]["data"], dtype=np.float64).reshape(3, 3)
        d = np.array(data["distortion_coefficients"]["data"], dtype=np.float64)
        r = np.array(data["rectification_matrix"]["data"], dtype=np.float64).reshape(3, 3)
        p = np.array(data["projection_matrix"]["data"], dtype=np.float64).reshape(3, 4)
        return CalibData(width, height, distortion_model, k, d, r, p)

    def _camera_info_from_calib(self, c: CalibData, frame_id: str) -> CameraInfo:
        msg = CameraInfo()
        msg.width = c.width
        msg.height = c.height
        msg.distortion_model = c.distortion_model
        msg.k = c.k.reshape(-1).tolist()
        msg.d = c.d.reshape(-1).tolist()
        msg.r = c.r.reshape(-1).tolist()
        msg.p = c.p.reshape(-1).tolist()
        msg.header.frame_id = frame_id
        return msg

    def _clone_camera_info(self, src: CameraInfo) -> CameraInfo:
        out = CameraInfo()
        out.width = src.width
        out.height = src.height
        out.distortion_model = src.distortion_model
        out.k = list(src.k)
        out.d = list(src.d)
        out.r = list(src.r)
        out.p = list(src.p)
        return out

    def _to_gray(self, msg: Image) -> np.ndarray | None:
        if msg.height <= 0 or msg.width <= 0:
            return None

        if msg.encoding in ("mono8", "8UC1"):
            needed = int(msg.step) * int(msg.height)
            data = np.frombuffer(msg.data, dtype=np.uint8)
            if data.size < needed:
                return None
            return data[:needed].reshape(msg.height, msg.step)[:, : msg.width].copy()

        if msg.encoding in ("bgr8", "rgb8"):
            needed = int(msg.step) * int(msg.height)
            data = np.frombuffer(msg.data, dtype=np.uint8)
            if data.size < needed:
                return None
            img = data[:needed].reshape(msg.height, msg.step)[:, : msg.width * 3].reshape(msg.height, msg.width, 3)
            if msg.encoding == "rgb8":
                return cv2.cvtColor(img, cv2.COLOR_RGB2GRAY)
            return cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)

        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self._last_warn_encoding > 2.0:
            self.get_logger().warn(f"Unsupported image encoding '{msg.encoding}'")
            self._last_warn_encoding = now
        return None

    def _mono8_msg(self, img: np.ndarray, stamp, frame_id: str) -> Image:
        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = frame_id
        msg.height = int(img.shape[0])
        msg.width = int(img.shape[1])
        msg.encoding = "mono8"
        msg.is_bigendian = 0
        msg.step = int(img.shape[1])
        msg.data = img.astype(np.uint8, copy=False).tobytes()
        return msg

    def _float32_msg(self, img: np.ndarray, stamp, frame_id: str) -> Image:
        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = frame_id
        msg.height = int(img.shape[0])
        msg.width = int(img.shape[1])
        msg.encoding = "32FC1"
        msg.is_bigendian = 0
        msg.step = int(img.shape[1]) * 4
        msg.data = np.asarray(img, dtype=np.float32).tobytes()
        return msg

    def _colorized_disparity_msg(self, disparity: np.ndarray, stamp, frame_id: str) -> Image:
        valid = np.isfinite(disparity) & (disparity > 0.0)
        vis = np.zeros(disparity.shape, dtype=np.uint8)
        if np.any(valid):
            min_d = float(np.percentile(disparity[valid], 2))
            max_d = float(np.percentile(disparity[valid], 98))
            span = max(1e-6, max_d - min_d)
            scaled = np.clip((disparity - min_d) / span, 0.0, 1.0)
            vis[valid] = (scaled[valid] * 255.0).astype(np.uint8)
        color = cv2.applyColorMap(vis, cv2.COLORMAP_JET)
        color[~valid] = 0

        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = frame_id
        msg.height = int(color.shape[0])
        msg.width = int(color.shape[1])
        msg.encoding = "bgr8"
        msg.is_bigendian = 0
        msg.step = int(color.shape[1]) * 3
        msg.data = color.tobytes()
        return msg


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SgbmDepthNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
