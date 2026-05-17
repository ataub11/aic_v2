#!/usr/bin/env python3
"""Subscribe to /center_camera/image_raw and save frames as JPEGs."""
import sys
import os
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image


class FrameSaver(Node):
    def __init__(self, out_dir: str, fps_cap: float = 10.0):
        super().__init__("frame_saver")
        os.makedirs(out_dir, exist_ok=True)
        self.out_dir = out_dir
        self.frame_n = 0
        self.min_interval = 1.0 / fps_cap
        self.last_save = 0.0
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.sub = self.create_subscription(
            Image, "/center_camera/image", self._cb, qos
        )
        self.get_logger().info(f"Saving frames to {out_dir} (cap {fps_cap} fps)")

    def _cb(self, msg: Image) -> None:
        now = time.monotonic()
        if now - self.last_save < self.min_interval:
            return
        self.last_save = now
        arr = np.frombuffer(msg.data, dtype=np.uint8)
        try:
            if msg.encoding in ("rgb8", "bgr8"):
                img = arr.reshape(msg.height, msg.width, 3)
                if msg.encoding == "rgb8":
                    img = img[:, :, ::-1].copy()
            elif msg.encoding == "mono8":
                img = arr.reshape(msg.height, msg.width)
            else:
                img = arr.reshape(msg.height, msg.width, -1)
        except ValueError:
            return
        fname = os.path.join(self.out_dir, f"frame_{self.frame_n:06d}.jpg")
        cv2.imwrite(fname, img, [cv2.IMWRITE_JPEG_QUALITY, 90])
        self.frame_n += 1


def main() -> None:
    out_dir = sys.argv[1] if len(sys.argv) > 1 else "/tmp/camera_frames"
    fps_cap = float(sys.argv[2]) if len(sys.argv) > 2 else 10.0
    rclpy.init()
    node = FrameSaver(out_dir, fps_cap)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().info(f"Saved {node.frame_n} frames to {node.out_dir}")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
