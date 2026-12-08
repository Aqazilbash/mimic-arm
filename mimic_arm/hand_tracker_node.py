import time 
import cv2 as cv
import numpy as np
import mediapipe as mp
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped
from std_msgs.msg import Bool
import message_filters
from cv_bridge import CvBridge
from mimic_arm.visuals import make_landmarkers, hand_side, to_pixels, draw_hand
from mimic_arm.smoothing import OneEuro3D
from rclpy.qos import qos_profile_sensor_data

class HandTracker(Node):

    def __init__(self):
        super().__init__('hand_tracker', automatically_declare_parameters_from_overrides=True)

        # load parameters from params.yaml
        self.load_params_to_attributes()

        # convert R_wc and t_wc
        self.R_wc = np.array(self.R_wc, dtype=float).reshape(3, 3)
        self.t_wc = np.array(self.t_wc, dtype=float)

        #Cv Bridge connecting ROS2 and CV
        self.bridge = CvBridge()

        # camera intrinsics, filled in by the first camera_info message
        self.fx = self.fy = self.cx = self.cy = None
        self.info_width = self.info_height = None
        # camera_info is published continuously, but the values never change, so
        # we only need the first message
        self.info_sub = self.create_subscription(
            CameraInfo,
            self.camera_info_topic,        # add to params.yaml
            self.on_camera_info,
            qos_profile_sensor_data)


        # initialize mediapipe instances, one for each camera side
        self.hands = make_landmarkers()

        # initial location
        self.hand_location = None
        self.hand_closed = False

        self.last_ts_ms = -1
        self.last_valid_t = None
        self.last_point = None

        # One Euro Smoothing Filter
        self.filter = OneEuro3D(freq=30.0,
                        mincutoff=self.one_euro_min_cutoff,
                        beta=self.one_euro_beta,
                        dcutoff=self.one_euro_d_cutoff)
        
        # camera images

        # message_filters subscribers recieve images, then pass these images into the synchronizer
        rgb  = message_filters.Subscriber(self, Image, self.color_topic)
        depth = message_filters.Subscriber(self, Image, self.depth_topic)
        self.sync = message_filters.ApproximateTimeSynchronizer([rgb, depth], self.sync_queue_size, self.sync_slop)

        #when a matched pair is found, run on_frames
        self.sync.registerCallback(self.on_frames)

        # hand location and state location publishers
        self.pose_pub   = self.create_publisher(PointStamped, self.pose_topic, 10)
        self.closed_pub = self.create_publisher(Bool, self.closed_topic, 10)

    def on_frames(self, rgb_msg, depth_msg):
        'runs when a matched pair is found, identifies hand location and publishes to topic'

        # can't deproject until intrinsics have arrived
        if self.fx is None:
            return
        
        # gets raw images
        rgb_frame = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding='bgr8')
        depth_frame = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough')

        # frame size check
        if not(depth_frame.shape[:2] == rgb_frame.shape[:2]):
            print("error: depth and rgb frame have different dimensions")
            return
        
        # get current timestamp in ms, stop if timestamp goes backwards (error)
        ts_ms = rgb_msg.header.stamp.sec * 1000 + rgb_msg.header.stamp.nanosec // 1_000_000
        if ts_ms <= self.last_ts_ms:
            return
        self.last_ts_ms = ts_ms

        # gets 3d hand location
        new_location = self.get_3d_hand_location(rgb_frame, depth_frame, ts_ms)

        # only updates location if valid location found from frames (skips update if mediapipe could not locate a hand in both frames)
        if new_location is None:
            return
        
        # converts location from camera frame to world frame
        self.hand_location = self.camera_to_world_frame(new_location, self.R_wc, self.t_wc)

        stamp = rgb_msg.header.stamp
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
        msg.header.stamp = rgb_msg.header.stamp
        msg.header.frame_id = self.world_frame
        msg.point.x, msg.point.y, msg.point.z = (float(v) for v in smoothed)
        self.pose_pub.publish(msg)


    
    def get_3d_hand_location(self, rgb_frame, depth_frame, ts_ms):
        'returns hand (X,Y,Z) in camera frame'

        # mediapipe reads RGB, opencv reads BGR
        rgb = cv.cvtColor(rgb_frame, cv.COLOR_BGR2RGB)
        mp_image_rgb = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)

        # finds hand landmarks on both frames
        result = self.hands.detect_for_video(mp_image_rgb, ts_ms)

        #enter location of hand
        h_rgb, w_rgb = rgb_frame.shape[:2] # get width and height of rgb frame
        (u, v) = self.find_hand_center(result, w_rgb, h_rgb)

        # if the hand is not detected in frame, skip
        if u is None:
            return None

        # detect if hand is closed or open, and publish
        closed = self.update_hand_closed(result.hand_world_landmarks[0])
        self.closed_pub.publish(Bool(data=bool(closed)))

        # for more consistent reading, take median depth of pixel window surrounding u,v
        Z = self.get_depth_sample(depth_frame, u, v)

        # if bad depth reading
        if Z is None:
            return None

        # if depth is outside range to get accurate results
        if Z < 0.2 or Z > 3:
            return None

        # deprojection
        X = (u - self.cx) * Z / self.fx
        Y = (v - self.cy) * Z / self.fy

        # find 3d coordinates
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

    def get_depth_sample(self, depth_img, u, v, k=3, min_valid=5, depth_scale=0.001):
        'returns the median depth (in meters) in a window with dims (2k+1)x(2k+1) pixels around pixel (u,v)'

        h, w = depth_img.shape[:2]

        # round float pixel coords to integer indices
        ui = int(round(u))
        vi = int(round(v))

        # if the hand center is outside the image, there is no depth to read
        if ui < 0 or ui >= w or vi < 0 or vi >= h:
            return None
        
        # clip window to the array bounds (avoids negative indices wrapping around)
        v0, v1 = max(vi - k, 0), min(vi + k + 1, h)
        u0, u1 = max(ui - k, 0), min(ui + k + 1, w)

        # take numpy indexes [row, column] = [v, u]
        window = depth_img[v0:v1, u0:u1]

        # keep only valid pixels (0 means no measurement)
        valid = window[(window > 0) & np.isfinite(window)]

        # too few valid pixels, reading is unreliable
        if valid.size < min_valid:
            return None

        # raw value in millimeters, convert to meters
        return float(np.median(valid)) * depth_scale

    def camera_to_world_frame(self, X_cam, R_wc, t_wc):
        return R_wc @ X_cam + t_wc

    def on_camera_info(self, msg):
        'stores pinhole intrinsics from the first camera_info message, then unsubscribes'

        # K = [fx 0 cx; 0 fy cy; 0 0 1], stored row-major as a flat list
        self.fx = msg.k[0]
        self.cx = msg.k[2]
        self.fy = msg.k[4]
        self.cy = msg.k[5]
        self.info_width = msg.width
        self.info_height = msg.height

        self.get_logger().info(
            f'intrinsics: fx={self.fx:.1f} fy={self.fy:.1f} '
            f'cx={self.cx:.1f} cy={self.cy:.1f} ({msg.width}x{msg.height})')

        # no need to keep listening
        self.destroy_subscription(self.info_sub)

    def update_hand_closed(self, landmarks):
        """Updates and returns self.hand_is_closed from one hand's 21 world landmarks."""
        pts = np.array([[p.x, p.y, p.z] for p in landmarks])
        wrist = pts[0]

        curled = 0
        extended = 0
        for knuckle, tip in ((5, 8), (9, 12), (13, 16), (17, 20)):    # index, middle, ring, pinky
            ratio = np.linalg.norm(pts[tip] - wrist) / np.linalg.norm(pts[knuckle] - wrist)
            if ratio < self.closed_ratio:
                curled += 1
            elif ratio > self.open_ratio:
                extended += 1

        if curled >= self.min_fingers_closed:
            self.hand_is_closed = True
        elif extended >= self.min_fingers_closed:
            self.hand_is_closed = False
        # otherwise keep the previous state
        return self.hand_is_closed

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
         self.hands.close()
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
