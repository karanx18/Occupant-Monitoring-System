import time
import numpy as np
import cv2

import rclpy
from rclpy.node import Node
from cv_bridge import CvBridge
from sensor_msgs.msg import Image

from pyorbbecsdk import Pipeline, Config, OBSensorType, OBFormat


def safe(fn, default=None):
    try:
        return fn()
    except Exception:
        return default


def frame_to_bgr_image(frame):
    w, h = frame.get_width(), frame.get_height()
    fmt = frame.get_format()
    data = np.asanyarray(frame.get_data())

    if fmt == OBFormat.RGB:
        return cv2.cvtColor(data.reshape((h, w, 3)), cv2.COLOR_RGB2BGR)
    if fmt == OBFormat.BGR:
        return data.reshape((h, w, 3))
    if fmt == OBFormat.YUYV:
        return cv2.cvtColor(data.reshape((h, w, 2)), cv2.COLOR_YUV2BGR_YUYV)
    if fmt == OBFormat.UYVY:
        return cv2.cvtColor(data.reshape((h, w, 2)), cv2.COLOR_YUV2BGR_UYVY)
    if fmt == OBFormat.MJPG:
        return cv2.imdecode(data, cv2.IMREAD_COLOR)
    if fmt == OBFormat.I420:
        return cv2.cvtColor(data.reshape((h * 3 // 2, w)), cv2.COLOR_YUV2BGR_I420)
    if fmt == OBFormat.NV12:
        return cv2.cvtColor(data.reshape((h * 3 // 2, w)), cv2.COLOR_YUV2BGR_NV12)
    if fmt == OBFormat.NV21:
        return cv2.cvtColor(data.reshape((h * 3 // 2, w)), cv2.COLOR_YUV2BGR_NV21)

    return None


class LiveGeminiCameraPublisher(Node):
    def __init__(self):
        super().__init__("live_gemini_camera_publisher")

        self.image_pub = self.create_publisher(Image, "/camera/image_raw", 10)
        self.bridge = CvBridge()

        self.pipeline = Pipeline()
        self.config = Config()

        color_list = self.pipeline.get_stream_profile_list(OBSensorType.COLOR_SENSOR)
        color_profile = safe(
            lambda: color_list.get_video_stream_profile(640, 480, OBFormat.MJPG, 15),
            None
        )

        if color_profile is None:
            color_profile = color_list.get_default_video_stream_profile()

        self.config.enable_stream(color_profile)
        self.pipeline.start(self.config)

        self.timer = self.create_timer(0.1, self.publish_frame)

        self.get_logger().info("Live Gemini camera publisher started")
        self.get_logger().info("Publishing /camera/image_raw only")

    def publish_frame(self):
        frames = self.pipeline.wait_for_frames(1000)

        if frames is None:
            self.get_logger().warn("No frames received from Gemini camera")
            return

        color_frame = frames.get_color_frame()

        if color_frame is None:
            self.get_logger().warn("No color frame received")
            return

        cv_image = frame_to_bgr_image(color_frame)

        if cv_image is None:
            self.get_logger().warn("Could not convert Gemini color frame")
            return

        cam_host_ns = time.time_ns()

        image_msg = self.bridge.cv2_to_imgmsg(cv_image, encoding="bgr8")
        image_msg.header.stamp.sec = int(cam_host_ns // 1_000_000_000)
        image_msg.header.stamp.nanosec = int(cam_host_ns % 1_000_000_000)
        image_msg.header.frame_id = "gemini2_color_frame"

        self.image_pub.publish(image_msg)

        self.get_logger().info("Published live Gemini camera frame")

    def destroy_node(self):
        try:
            self.pipeline.stop()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = LiveGeminiCameraPublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
