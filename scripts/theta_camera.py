#!/usr/bin/env python3
import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CompressedImage
from cv_bridge import CvBridge


def gstreamer_pipeline(mode):
    return (
        f"thetauvcsrc mode={mode} ! video/x-h264 ! h264parse ! avdec_h264 ! videoconvert ! video/x-raw,format=BGR ! appsink"
    )


class ThetaCameraNode(Node):
    def __init__(self):
        super().__init__('theta_camera')
        self.get_logger().info("theta camera started")

        # パラメータの宣言とデフォルト値の設定
        self.declare_parameter('mode', '2K')
        
        mode = self.get_parameter('mode').get_parameter_value().string_value

        # mode が "2K" または "4K" でない場合はエラーを出力し、デフォルト値 "4K" を使用
        if mode not in ["2K", "4K"]:
            self.get_logger().error(f"Invalid mode '{mode}'. Using default mode '4K'.")
            mode = "4K"

        src = gstreamer_pipeline(mode)
        
        self.pub_theta_camera = self.create_publisher(Image, "~/image", 10)
        
        self.get_logger().info(f"Using pipeline: {src}")

        self.cap = cv2.VideoCapture(src, cv2.CAP_GSTREAMER)
        self.bridge = CvBridge()

        # タイマーを使用してフレーム処理を行う
        timer_period = 0.033  # 30 FPS
        self.timer = self.create_timer(timer_period, self.timer_callback)

    def timer_callback(self):
        ret, frame = self.cap.read()
        try:
            if frame is not None:
                timestamp = self.get_clock().now().to_msg()
                msg = self.bridge.cv2_to_imgmsg(frame, "bgr8")
                msg.header.stamp = timestamp
                msg.header.frame_id = "theta_camera"
                self.pub_theta_camera.publish(msg)
        except Exception as e:
            self.get_logger().error(f"Error publishing image: {e}")

    def destroy_node(self):
        self.cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    
    theta_camera_node = ThetaCameraNode()
    
    try:
        rclpy.spin(theta_camera_node)
    except KeyboardInterrupt:
        pass
    finally:
        theta_camera_node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()