import time
import cv2 as cv
import mediapipe as mp
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import PointStamped
from std_msgs.msg import Bool
import message_filters

class HandTracker(Node):

    def __init__(self):
        super().__init__('hand tracker')

        # camera images

        # message_filters subscribers recieve images, then pass these images into the synchronizer
        left  = message_filters.Subscriber(self, Image, '/stereo/left/image_raw')
        right = message_filters.Subscriber(self, Image, '/stereo/right/image_raw')
        self.sync = message_filters.ApproximateTimeSynchronizer([left, right], 5, 0.02)

        #when a matched pair is found, run on_frames
        self.sync.registerCallback(self.on_frames)


        # hand location and state location publishers
        self.pose_pub   = self.create_publisher(PointStamped, '/hand/pose', 10)
        self.closed_pub = self.create_publisher(Bool, '/hand/closed', 10)

    def on_frames():
        pass

def main():
    rclpy.init()
    rclpy.spin(HandTracker())
    rclpy.shutdown()
