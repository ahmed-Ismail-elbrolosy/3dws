#!/usr/bin/env python3
"""Real-time depth enhancement node for /rov/stereo/depth."""

from __future__ import annotations

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image


COLORMAPS = {
    "turbo": cv2.COLORMAP_TURBO,
    "jet": cv2.COLORMAP_JET,
    "inferno": cv2.COLORMAP_INFERNO,
    "viridis": cv2.COLORMAP_VIRIDIS,
}


class LingbotDepthNode(Node):
    def __init__(self) -> None:
        super().__init__("lingbot_depth_node")

        self.declare_parameter("input_topic", "/rov/stereo/depth")
        self.declare_parameter("output_topic", "/rov/stereo/depth_enhanced")
        self.declare_parameter("output_color_topic", "/rov/stereo/depth_enhanced/colorized")
        self.declare_parameter("min_depth_m", 0.2)
        self.declare_parameter("max_depth_m", 12.0)
        self.declare_parameter("hole_fill_kernel", 5)
        self.declare_parameter("hole_fill_min_neighbors", 6)
        self.declare_parameter("hole_fill_iterations", 2)
        self.declare_parameter("bilateral_d", 5)
        self.declare_parameter("bilateral_sigma_color_m", 0.12)
        self.declare_parameter("bilateral_sigma_space_px", 5.0)
        self.declare_parameter("temporal_alpha", 0.65)
        self.declare_parameter("publish_colorized", True)
        self.declare_parameter("color_map", "turbo")

        self.input_topic = self.get_parameter("input_topic").value
        self.output_topic = self.get_parameter("output_topic").value
        self.output_color_topic = self.get_parameter("output_color_topic").value
        self.min_depth_m = float(self.get_parameter("min_depth_m").value)
        self.max_depth_m = float(self.get_parameter("max_depth_m").value)

        self.hole_fill_kernel = int(self.get_parameter("hole_fill_kernel").value)
        self.hole_fill_min_neighbors = int(self.get_parameter("hole_fill_min_neighbors").value)
        self.hole_fill_iterations = int(self.get_parameter("hole_fill_iterations").value)

        self.bilateral_d = int(self.get_parameter("bilateral_d").value)
        self.bilateral_sigma_color_m = float(self.get_parameter("bilateral_sigma_color_m").value)
        self.bilateral_sigma_space_px = float(self.get_parameter("bilateral_sigma_space_px").value)
        self.temporal_alpha = float(self.get_parameter("temporal_alpha").value)

        self.publish_colorized = bool(self.get_parameter("publish_colorized").value)
        self.color_map_name = str(self.get_parameter("color_map").value).lower()
        if self.color_map_name not in COLORMAPS:
            self.get_logger().warn(
                f"Unsupported color_map '{self.color_map_name}', using 'turbo'"
            )
            self.color_map_name = "turbo"
        self.color_map = COLORMAPS[self.color_map_name]

        if self.min_depth_m >= self.max_depth_m:
            self.get_logger().warn(
                "min_depth_m >= max_depth_m; using defaults 0.2..12.0 m"
            )
            self.min_depth_m = 0.2
            self.max_depth_m = 12.0

        self.hole_fill_kernel = max(1, self.hole_fill_kernel)
        if self.hole_fill_kernel % 2 == 0:
            self.hole_fill_kernel += 1

        self.hole_fill_min_neighbors = max(1, self.hole_fill_min_neighbors)
        self.hole_fill_iterations = max(0, self.hole_fill_iterations)
        self.bilateral_d = max(1, self.bilateral_d)
        if self.bilateral_d % 2 == 0:
            self.bilateral_d += 1
        self.bilateral_sigma_color_m = max(1e-3, self.bilateral_sigma_color_m)
        self.bilateral_sigma_space_px = max(1e-3, self.bilateral_sigma_space_px)
        self.temporal_alpha = float(np.clip(self.temporal_alpha, 0.0, 1.0))

        self.prev_depth: np.ndarray | None = None
        self.frame_count = 0

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.depth_sub = self.create_subscription(
            Image,
            self.input_topic,
            self.depth_callback,
            sensor_qos,
        )
        self.depth_pub = self.create_publisher(Image, self.output_topic, sensor_qos)
        self.color_pub = None
        if self.publish_colorized:
            self.color_pub = self.create_publisher(Image, self.output_color_topic, sensor_qos)

        self.get_logger().info(
            "Lingbot depth node started: "
            f"{self.input_topic} -> {self.output_topic}, "
            f"range={self.min_depth_m:.2f}..{self.max_depth_m:.2f}m, "
            f"kernel={self.hole_fill_kernel}, bilateral_d={self.bilateral_d}, "
            f"alpha={self.temporal_alpha:.2f}, colorized={self.publish_colorized}"
        )

    def depth_callback(self, msg: Image) -> None:
        if msg.encoding not in ("32FC1", "TYPE_32FC1"):
            self.get_logger().warn(
                f"Unsupported depth encoding '{msg.encoding}', expected 32FC1"
            )
            return

        depth = self._depth_from_image(msg)
        if depth is None:
            return

        enhanced = self._enhance_depth(depth)
        self.depth_pub.publish(self._depth_to_image(enhanced, msg))

        if self.color_pub is not None:
            color = self._depth_to_color(enhanced)
            self.color_pub.publish(self._color_to_image(color, msg))

        self.frame_count += 1
        if self.frame_count % 120 == 1:
            valid_ratio = 100.0 * float(np.isfinite(enhanced).sum()) / float(enhanced.size)
            self.get_logger().info(
                f"Enhanced depth frames={self.frame_count}, valid={valid_ratio:.1f}%"
            )

    def _depth_from_image(self, msg: Image) -> np.ndarray | None:
        if msg.step < msg.width * 4:
            self.get_logger().error(
                f"Invalid depth step={msg.step} for width={msg.width}"
            )
            return None

        row_stride_f32 = msg.step // 4
        expected = row_stride_f32 * msg.height
        flat = np.frombuffer(msg.data, dtype=np.float32)
        if flat.size < expected:
            self.get_logger().error(
                f"Depth payload too small: {flat.size} < expected {expected}"
            )
            return None

        depth = flat[:expected].reshape(msg.height, row_stride_f32)[:, : msg.width].copy()

        if msg.is_bigendian:
            depth = depth.byteswap().view(np.float32)

        return depth

    def _enhance_depth(self, depth: np.ndarray) -> np.ndarray:
        work = depth.astype(np.float32, copy=True)

        valid = (
            np.isfinite(work)
            & (work >= self.min_depth_m)
            & (work <= self.max_depth_m)
        )
        work[~valid] = np.nan

        for _ in range(self.hole_fill_iterations):
            valid = np.isfinite(work)
            if np.all(valid):
                break

            depth_zeroed = np.where(valid, work, 0.0).astype(np.float32)
            count = cv2.boxFilter(
                valid.astype(np.float32),
                ddepth=-1,
                ksize=(self.hole_fill_kernel, self.hole_fill_kernel),
                normalize=False,
                borderType=cv2.BORDER_REPLICATE,
            )
            total = cv2.boxFilter(
                depth_zeroed,
                ddepth=-1,
                ksize=(self.hole_fill_kernel, self.hole_fill_kernel),
                normalize=False,
                borderType=cv2.BORDER_REPLICATE,
            )

            fillable = (~valid) & (count >= float(self.hole_fill_min_neighbors))
            if not np.any(fillable):
                break

            work[fillable] = total[fillable] / count[fillable]

        valid = np.isfinite(work)
        bilateral_input = np.where(valid, work, 0.0).astype(np.float32)
        smoothed = cv2.bilateralFilter(
            bilateral_input,
            d=self.bilateral_d,
            sigmaColor=self.bilateral_sigma_color_m,
            sigmaSpace=self.bilateral_sigma_space_px,
        )
        smoothed[~valid] = np.nan

        if self.prev_depth is not None and self.prev_depth.shape == smoothed.shape:
            curr_valid = np.isfinite(smoothed)
            prev_valid = np.isfinite(self.prev_depth)

            both_valid = curr_valid & prev_valid
            if np.any(both_valid):
                smoothed[both_valid] = (
                    self.temporal_alpha * smoothed[both_valid]
                    + (1.0 - self.temporal_alpha) * self.prev_depth[both_valid]
                )

            recover_from_prev = (~curr_valid) & prev_valid
            if np.any(recover_from_prev):
                smoothed[recover_from_prev] = self.prev_depth[recover_from_prev]

        final_valid = (
            np.isfinite(smoothed)
            & (smoothed >= self.min_depth_m)
            & (smoothed <= self.max_depth_m)
        )
        out = np.full_like(smoothed, np.nan, dtype=np.float32)
        out[final_valid] = smoothed[final_valid]

        self.prev_depth = out.copy()
        return out

    def _depth_to_image(self, depth: np.ndarray, src: Image) -> Image:
        out = Image()
        out.header = src.header
        out.height = src.height
        out.width = src.width
        out.encoding = "32FC1"
        out.is_bigendian = 0
        out.step = src.width * 4
        out.data = depth.astype(np.float32).tobytes()
        return out

    def _depth_to_color(self, depth: np.ndarray) -> np.ndarray:
        valid = np.isfinite(depth)
        gray = np.zeros(depth.shape, dtype=np.uint8)

        if np.any(valid):
            span = max(1e-6, self.max_depth_m - self.min_depth_m)
            normalized = np.clip((depth - self.min_depth_m) / span, 0.0, 1.0)
            gray[valid] = (255.0 * (1.0 - normalized[valid])).astype(np.uint8)

        color = cv2.applyColorMap(gray, self.color_map)
        color[~valid] = 0
        return color

    def _color_to_image(self, color: np.ndarray, src: Image) -> Image:
        out = Image()
        out.header = src.header
        out.height = src.height
        out.width = src.width
        out.encoding = "bgr8"
        out.is_bigendian = 0
        out.step = src.width * 3
        out.data = color.tobytes()
        return out


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LingbotDepthNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
