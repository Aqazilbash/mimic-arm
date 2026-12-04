import time 
import cv2 as cv
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import pyrealsense2 as rs

class CameraNode(Node):

    def __init__(self):
        super().__init__('camera')
        self.pipeline = rs.pipeline()
        self.pipeline.start()

        self.bridge = CvBridge()

        self.color_publisher = self.create_publisher(Image, "/camera_color", 10)
        self.depth_publisher = self.create_publisher(Image, "/camera_depth", 10)

        self.timer_period = .01
        self.timer = self.create_timer(self.timer_period, self.run_loop)

    def run_loop(self):
        frames = self.pipeline.wait_for_frames()
        color_frame = frames.get_color_frame()
        depth_frame = frames.get_depth_frame()

        if not color_frame or not depth_frame:
            return

        color_np = np.asanyarray(color_frame.get_data())
        color_msg = self.bridge.cv2_to_imgmsg(color_np, encoding="bgr8")
        self.color_publisher.publish(color_msg)

        depth_np = np.asanyarray(depth_frame.get_data())
        depth_msg = self.bridge.cv2_to_imgmsg(depth_np, encoding="bgr8")
        self.depth_publisher.publish(depth_msg)

    def destroy_node(self):
        self.pipeline.stop()
        super().destroy_node()

def main():
    rclpy.init()
    node = CameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
