#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
RealSense compressed publisher (ROS2 / rclpy)

- Read config from YAML: --config /path/to/realsense_pub.yaml
- Publish:
  * RGB as sensor_msgs/CompressedImage (jpeg)
  * Depth as sensor_msgs/CompressedImage (png, lossless uint16)
  * CameraInfo (scaled intrinsics)

Typical run inside wlan-domain container:
  source /opt/ros/humble/setup.bash
  python3 realsense_image_pub.py --config /bridge_cfg/realsense_pub.yaml
"""

import argparse
import os
import sys
import time
from dataclasses import dataclass
from typing import Any, Dict, Optional, Tuple

import yaml
import numpy as np
import cv2

import pyrealsense2 as rs

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import CameraInfo, CompressedImage


def _deep_get(d: Dict[str, Any], keys, default=None):
    cur = d
    for k in keys:
        if not isinstance(cur, dict) or k not in cur:
            return default
        cur = cur[k]
    return cur


@dataclass
class PubTopics:
    rgb_compressed: str
    depth_compressed: str
    camera_info: str


@dataclass
class RSInput:
    width: int
    height: int
    fps: int


@dataclass
class RSOutput:
    width: int
    height: int


@dataclass
class CompressCfg:
    jpeg_quality: int
    depth_png_level: int


@dataclass
class AppCfg:
    enable_color: bool
    enable_depth: bool
    topics: PubTopics
    frame_id: str
    rs_input: RSInput
    rs_output: RSOutput
    compress: CompressCfg


def load_config(path: str) -> AppCfg:
    if not path or not os.path.isfile(path):
        raise FileNotFoundError(f"Config file not found: {path}")

    with open(path, "r") as f:
        y = yaml.safe_load(f) or {}

    # Allow either top-level or under "realsense:"
    root = y.get("realsense", y)

    enable_color = bool(_deep_get(root, ["enable_color"], True))
    enable_depth = bool(_deep_get(root, ["enable_depth"], True))

    topics = PubTopics(
        rgb_compressed=str(_deep_get(root, ["topics", "rgb_compressed"], "/wide_angle/rgb/compressed")),
        depth_compressed=str(_deep_get(root, ["topics", "depth_compressed"], "/wide_angle/depth/compressed")),
        camera_info=str(_deep_get(root, ["topics", "camera_info"], "/wide_angle/camera_info")),
    )

    frame_id = str(_deep_get(root, ["frame_id"], "wide_angle_camera_front_camera_parent"))

    rs_in = RSInput(
        width=int(_deep_get(root, ["input", "width"], 640)),
        height=int(_deep_get(root, ["input", "height"], 480)),
        fps=int(_deep_get(root, ["input", "fps"], 30)),
    )

    rs_out = RSOutput(
        width=int(_deep_get(root, ["output", "width"], 299)),
        height=int(_deep_get(root, ["output", "height"], 224)),
    )

    comp = CompressCfg(
        jpeg_quality=int(_deep_get(root, ["compress", "jpeg_quality"], 70)),
        depth_png_level=int(_deep_get(root, ["compress", "png_level"], 3)),
    )

    # sanity clamp
    comp.jpeg_quality = max(1, min(100, comp.jpeg_quality))
    comp.depth_png_level = max(0, min(9, comp.depth_png_level))

    return AppCfg(
        enable_color=enable_color,
        enable_depth=enable_depth,
        topics=topics,
        frame_id=frame_id,
        rs_input=rs_in,
        rs_output=rs_out,
        compress=comp,
    )


class RealSenseCompressedPublisher(Node):
    def __init__(self, cfg: AppCfg):
        super().__init__("realsense_image_pub")

        self.cfg = cfg

        self.get_logger().info("=== RealSense Compressed Publisher (ROS2) ===")
        self.get_logger().info(f"enable_color={cfg.enable_color}, enable_depth={cfg.enable_depth}")
        self.get_logger().info(f"frame_id={cfg.frame_id}")
        self.get_logger().info(f"input: {cfg.rs_input.width}x{cfg.rs_input.height} @ {cfg.rs_input.fps}Hz")
        self.get_logger().info(f"output: {cfg.rs_output.width}x{cfg.rs_output.height}")
        self.get_logger().info(f"topics: rgb={cfg.topics.rgb_compressed}, depth={cfg.topics.depth_compressed}, info={cfg.topics.camera_info}")
        self.get_logger().info(f"jpeg_quality={cfg.compress.jpeg_quality}, depth_png_level={cfg.compress.depth_png_level}")

        # Publishers
        self.pub_rgb = self.create_publisher(CompressedImage, cfg.topics.rgb_compressed, qos_profile_sensor_data)
        self.pub_depth = self.create_publisher(CompressedImage, cfg.topics.depth_compressed, qos_profile_sensor_data)
        self.pub_info = self.create_publisher(CameraInfo, cfg.topics.camera_info, qos_profile_sensor_data)

        # RealSense setup
        self.pipeline = rs.pipeline()
        self.rs_cfg = rs.config()

        if cfg.enable_color:
            self.rs_cfg.enable_stream(
                rs.stream.color,
                cfg.rs_input.width,
                cfg.rs_input.height,
                rs.format.bgr8,
                cfg.rs_input.fps,
            )
        if cfg.enable_depth:
            self.rs_cfg.enable_stream(
                rs.stream.depth,
                cfg.rs_input.width,
                cfg.rs_input.height,
                rs.format.z16,
                cfg.rs_input.fps,
            )

        self.profile = self.pipeline.start(self.rs_cfg)

        # Align depth to color when both enabled
        self.align = None
        if cfg.enable_color and cfg.enable_depth:
            self.align = rs.align(rs.stream.color)

        # CameraInfo: compute scaled intrinsics from color stream if available,
        # otherwise try depth stream.
        intr = self._get_intrinsics(prefer_color=cfg.enable_color)
        self.camera_info_msg = self._make_camera_info(intr, cfg.rs_output.width, cfg.rs_output.height, cfg.frame_id)

        # Timer loop
        self.period = 1.0 / float(cfg.rs_input.fps) if cfg.rs_input.fps > 0 else 0.033
        self.timer = self.create_timer(self.period, self._tick)

        # stats
        self._last_stat_t = time.time()
        self._count = 0

    def _get_intrinsics(self, prefer_color: bool):
        try:
            if prefer_color:
                stream = self.profile.get_stream(rs.stream.color)
            else:
                stream = self.profile.get_stream(rs.stream.depth)
            vsp = rs.video_stream_profile(stream)
            return vsp.get_intrinsics()
        except Exception:
            # fallback: try the other stream
            stream = self.profile.get_stream(rs.stream.depth if prefer_color else rs.stream.color)
            vsp = rs.video_stream_profile(stream)
            return vsp.get_intrinsics()

    def _make_camera_info(self, intr, out_w: int, out_h: int, frame_id: str) -> CameraInfo:
        sx = out_w / float(intr.width)
        sy = out_h / float(intr.height)

        msg = CameraInfo()
        msg.header.frame_id = frame_id
        msg.width = out_w
        msg.height = out_h
        msg.distortion_model = "plumb_bob"

        # K (row-major)
        msg.k = [
            intr.fx * sx, 0.0, intr.ppx * sx,
            0.0, intr.fy * sy, intr.ppy * sy,
            0.0, 0.0, 1.0
        ]
        # P
        msg.p = [
            intr.fx * sx, 0.0, intr.ppx * sx, 0.0,
            0.0, intr.fy * sy, intr.ppy * sy, 0.0,
            0.0, 0.0, 1.0, 0.0
        ]
        # R
        msg.r = [1.0, 0.0, 0.0,
                 0.0, 1.0, 0.0,
                 0.0, 0.0, 1.0]

        # D
        coeffs = list(intr.coeffs) if hasattr(intr, "coeffs") else [0, 0, 0, 0, 0]
        if len(coeffs) < 5:
            coeffs = (coeffs + [0.0] * 5)[:5]
        msg.d = coeffs[:5]
        return msg

    def _tick(self):
        try:
            frames = self.pipeline.wait_for_frames()

            if self.align is not None:
                frames = self.align.process(frames)

            color_frame = frames.get_color_frame() if self.cfg.enable_color else None
            depth_frame = frames.get_depth_frame() if self.cfg.enable_depth else None

            if self.cfg.enable_color and not color_frame:
                return
            if self.cfg.enable_depth and not depth_frame:
                return

            stamp = self.get_clock().now().to_msg()

            # publish CameraInfo
            self.camera_info_msg.header.stamp = stamp
            self.camera_info_msg.header.frame_id = self.cfg.frame_id
            self.pub_info.publish(self.camera_info_msg)

            # RGB
            if color_frame:
                color = np.asanyarray(color_frame.get_data())  # BGR8
                color_rs = cv2.resize(
                    color,
                    (self.cfg.rs_output.width, self.cfg.rs_output.height),
                    interpolation=cv2.INTER_LINEAR,
                )

                ok, enc = cv2.imencode(
                    ".jpg",
                    color_rs,
                    [int(cv2.IMWRITE_JPEG_QUALITY), int(self.cfg.compress.jpeg_quality)],
                )
                if ok:
                    msg = CompressedImage()
                    msg.header.stamp = stamp
                    msg.header.frame_id = self.cfg.frame_id
                    msg.format = "jpeg"
                    msg.data = enc.tobytes()
                    self.pub_rgb.publish(msg)

            # Depth (uint16) -> PNG lossless
            if depth_frame:
                depth = np.asanyarray(depth_frame.get_data())  # uint16
                depth_rs = cv2.resize(
                    depth,
                    (self.cfg.rs_output.width, self.cfg.rs_output.height),
                    interpolation=cv2.INTER_NEAREST,
                )

                ok, enc = cv2.imencode(
                    ".png",
                    depth_rs,
                    [int(cv2.IMWRITE_PNG_COMPRESSION), int(self.cfg.compress.depth_png_level)],
                )
                if ok:
                    msg = CompressedImage()
                    msg.header.stamp = stamp
                    msg.header.frame_id = self.cfg.frame_id
                    # 标注一下 depth 类型（可选）
                    msg.format = "png; depth=16UC1"
                    msg.data = enc.tobytes()
                    self.pub_depth.publish(msg)

            # stats (every ~2s)
            self._count += 1
            now = time.time()
            if now - self._last_stat_t > 2.0:
                hz = self._count / (now - self._last_stat_t)
                self.get_logger().info(f"publish loop ~{hz:.1f} Hz")
                self._last_stat_t = now
                self._count = 0

        except Exception as e:
            self.get_logger().error(f"tick error: {e}")

    def destroy_node(self):
        try:
            self.pipeline.stop()
        except Exception:
            pass
        super().destroy_node()


def parse_args():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", type=str, required=True, help="Path to realsense_pub.yaml")
    return ap.parse_args()


def main():
    args = parse_args()
    cfg = load_config(args.config)

    rclpy.init()
    node = RealSenseCompressedPublisher(cfg)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()