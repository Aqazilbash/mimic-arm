""" DO NOT USE THIS CODE
previous WIP code for stereo camera image, kept for posterity. Use hand_tracker_node.py
"""

import time 
import cv2 as cv
import numpy as np
import mediapipe as mp
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import PointStamped
from std_msgs.msg import Bool
import message_filters
from cv_bridge import CvBridge
from mimic_arm.visuals import make_landmarkers, hand_side, to_pixels, draw_hand
from mimic_arm.smoothing import OneEuro3D

class HandTracker(Node):

    def __init__(self):
        super().__init__('hand_tracker', automatically_declare_parameters_from_overrides=True)

        # load parameters from params.yaml
        self.load_params_to_attributes()

        #Cv Bridge connecting ROS2 and CV
        self.bridge = CvBridge()

        #TODO: load calibration parameters from file (see doc for all parameters needed)

        # initialize mediapipe instances, one for each camera side
        self.hands_L = make_landmarkers()
        self.hands_R = make_landmarkers()

        # initial location
        self.hand_location = None

        self.last_ts_ms = -1

        # One Euro Smoothing Filter
        self.filter = OneEuro3D(freq=30.0,
                        mincutoff=self.one_euro_min_cutoff,
                        beta=self.one_euro_beta,
                        dcutoff=self.one_euro_d_cutoff)
        
        # camera images
        # TODO: connect to camera, read left and right frames as published to the /stereo topics

        # message_filters subscribers recieve images, then pass these images into the synchronizer
        left  = message_filters.Subscriber(self, Image, self.left_image_topic)
        right = message_filters.Subscriber(self, Image, self.right_image_topic)
        self.sync = message_filters.ApproximateTimeSynchronizer([left, right], self.sync_queue_size, self.sync_slop)

        #when a matched pair is found, run on_frames
        self.sync.registerCallback(self.on_frames)

        # hand location and state location publishers
        self.pose_pub   = self.create_publisher(PointStamped, self.pose_topic, 10)
        self.closed_pub = self.create_publisher(Bool, self.closed_topic, 10)

    def on_frames(self, left_msg, right_msg):
        'runs when a matched pair is found, identifies hand location and publishes to topic'

        # gets raw images
        left_raw = self.bridge.imgmsg_to_cv2(left_msg, desired_encoding='bgr8')
        right_raw = self.bridge.imgmsg_to_cv2(right_msg, desired_encoding='bgr8')

        # TODO: frame size check
        
        # undistorts images
        left_frame = self.undistort_image(left_raw, "left")
        right_frame = self.undistort_image(right_raw, "right")

        # get current timestamp in ms, stop if timestamp goes backwards (error)
        ts_ms = left_msg.header.stamp.sec * 1000 + left_msg.header.stamp.nanosec // 1_000_000
        if ts_ms <= self.last_ts_ms:
            return
        self.last_ts_ms = ts_ms

        # gets 3d hand location based on undistorted image
        new_location = self.get_3d_hand_location(left_frame, right_frame, ts_ms)

        # only updates location if valid location found from frames (skips update if mediapipe could not locate a hand in both frames)
        if new_location is None:
            return
        
        # converts location from camera frame to world frame
        self.hand_location = self.camera_to_world_frame(new_location, self.R_wc, self.t_wc)

        stamp = left_msg.header.stamp
        t = stamp.sec + stamp.nanosec * 1e-9
        raw = self.hand_location

        # if there is a long gap since last valid pose, reset the filter
        if self.last_valid_t is not None and (t - self.last_valid_t) > self.reset_filter_after:
            self.filter.reset()
            self.last_point = None

        # if last jump is implausibly high, skip
        if self.last_point is not None:
            if np.linalg.norm(raw - self.last_point) > self.max_jump_m:
                return
            
        smoothed = self.filter(raw, t)
        self.last_point = smoothed
        self.last_valid_t = t
        self.hand_location = smoothed

        # publishes hand location to /hand/pose
        msg = PointStamped()
        msg.header.stamp = left_msg.header.stamp
        msg.header.frame_id = self.world_frame
        msg.point.x, msg.point.y, msg.point.z = (float(v) for v in smoothed)
        self.pose_pub.publish(msg)

        # TODO: publishes hand state to /hand/closed

    def undistort_image(self, frame, side):
            # undistorts raw image based on maps determined by camera calibration
            # returns numpy array 
    
            if side == "left":
                img = cv.remap(frame, self.map1_L, self.map2_L, interpolation=cv.INTER_LINEAR)
            else:
                img = cv.remap(frame, self.map1_R, self.map2_R, interpolation=cv.INTER_LINEAR)
            return img
    
    def get_3d_hand_location(self, left_frame, right_frame, ts_ms):
        'returns hand (X,Y,Z) in camera frame'

        # mediapipe reads RGB, opencv reads BGR
        rgb_l = cv.cvtColor(left_frame, cv.COLOR_BGR2RGB)
        mp_image_left = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb_l)
        rgb_r = cv.cvtColor(right_frame, cv.COLOR_BGR2RGB)
        mp_image_right = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb_r)

        # finds hand landmarks on both frames
        result_L = self.hands_L.detect_for_video(mp_image_left, ts_ms)
        result_R = self.hands_R.detect_for_video(mp_image_right, ts_ms)

        # find center location of hand in left & right frames, and disparity between them
        hL, wL = left_frame.shape[:2] # get width and height of left frame
        hR, wR = left_frame.shape[:2] # get width and height of right frame
        (uL, vL) = self.find_hand_center(result_L, wL, hL)
        (uR, vR) = self.find_hand_center(result_R, wR, hR)

        # if the hand is not detected in either frame, skip
        if uL is None or uR is None:
            return None

        disparity = uL - uR

        # vL and vR should be very similiar, and disparity should be positive to avoid bad read
        if abs(vL - vR) > self.max_row_mismatch_px:
            return None
        if disparity < self.min_disparity_px:
            return None

        # find 3d coordinates
        pt = np.array([[[uL, vL, disparity]]], dtype = np.float32)
        X,Y,Z = cv.perspectiveTransform(pt, self.Q)[0,0]
        return np.array([X,Y,Z])
        

    def find_hand_center(self, result, width, height):
         # averages location of landmarks [0,5,9,13,17] to find hand center location, in pixel coordinates
         
         landmarks_to_avg = [0, 5, 9, 13, 17]

        # check if list is empty, meaning no hand is detected
         if not result.hand_landmarks:
            return None, None

         landmarks = result.hand_landmarks[0]   # list of 21 landmarks
         xs = [landmarks[i].x for i in landmarks_to_avg]         # normalized 0..1
         ys = [landmarks[i].y for i in landmarks_to_avg]

         u = float(np.mean(xs)) * width                  # convert to pixels
         v = float(np.mean(ys)) * height
         return u, v

    def camera_to_world_frame(self, X_cam, R_wc, t_wc):
        return R_wc @ X_cam + t_wc

    def load_params_to_attributes(self):
        """Copy every parameter from the hand_tracker section of params.yaml
        (plus anything the launch file injects) onto self."""
        for name, param in self.get_parameters_by_prefix('').items():
            if name == 'use_sim_time':          # built-in ROS parameter, not ours
                continue
            attr = name.replace('.', '_')       # 'one_euro.beta' -> 'one_euro_beta'
            setattr(self, attr, param.value)
            self.get_logger().debug(f'self.{attr} = {param.value!r}')
    
    def destroy_node(self):
         self.hands_L.close()
         self.hands_R.close()
         super().destroy_node()

    
    

def main():
    rclpy.init()
    node = HandTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
