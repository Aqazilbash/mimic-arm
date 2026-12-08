# Mimic Arm

Team: Alex Qazilbash, Pepper Wang, Liam Brennan, Ophelia Lonzo, Maddy Fahey

---

## Milestone 1

### Code Architecture

We've written pseudocode for camera calibration and calculating hand position, and we've determined that we will be using Mediapipe for gesture detection and Cv2 for processing camera input.

**Requirements:** Numpy, Cv2, Mediapipe, Matplotlib

**Reference Frames**
* Camera Frame
* World Frame
  * Origin is center of hand space
* Robot Frame
  * Identical to World Frame (in that no translation between the two is needed), the hand location in the world frame will be the same location the robot attempts to move the end effector to

**Camera translation**
* Intrinsic calibration - need K matrix
  * Find from camera documentation, or with Zhang's method (checkerboard)

**Calibration Process (do once)**
* For each camera:
  * 10+ pictures of checkerboard is laid out on floor/table in the hand space, moved around & tilted
  * for each image:
    * Run `cv.findChessboardCorners()`
    * Increase accuracy with `cv.cornerSubPix()`
    * Add object points (3d coords) and image points (2d coords) to arrays
    * For confirmation, display corners with `cv.drawChessboardCorners()`
  * `cv.calibrateCamera()` takes in these object points & image points, returns camera matrix, distortion coefficients, rotation & translation vectors, etc
* `cv.stereoCalibrate()`
* `cv.stereoRectify()`
* Find Camera Frame -> World Frame transformation using solvePnP on rectified left image

**Class CameraSystem**
* `undistort_image`
  * Takes a frame from left side camera, on this frame, runs `cv.getOptimalNewCameraMatrix()`, then `cv.undistort()`, using camera calibration data gathered at start
* `get_3d_hand_location`
  * Returns: the 3-dimensional location of the hand in the world frame, this is the location to be passed into arm inverse kinematics
  * Calls: `get_2d_hand_location`, `get_hand_depth`
* `get_2d_hand_location`
  * Returns: the (x,y) (or (x,z)) coordinates for the center of the hand
  * Runs mediapipe hand detection on the undistorted image to get image points (x,y) position of hand in space
* `get_hand_depth`
  * Returns: depth value, the distance between camera and hand
  * Stereo Matching
    * Finds the 2D location of the hand on the left side camera (PL)
    * Uses this window as template to find matching window of the same size in the right side camera image
    * Uses sum of squared differences to identify most similar window
    * Takes center of matching window as PR
    * With PL and PR, finds difference between horizontal components as disparity
  * Finds Z (distance between camera center and point) by computing (focal length / physical size of pixel in camera center) * (Baseline dist. btw. left and right cameras / Disparity)
* `hand_closed`
  * Returns: boolean value, True if hand is closed, False if open
  * Uses mediapipe to determine state

**Arm_IK**

Use the existing Interbotix Python API
* Python-ROS interface built on top of the Interbotix ROS interface
  * Launch
    * `ros2 launch interbotix_xsarm_control xsarm_control.launch.py robot_model:=wx250s`
  * Input
    * 3D hand location in the world frame (same as robot frame) from `get_3d_hand_location`
  * Functions
    * `set_ee_pose_components(x, y, z)`
      * moves the end effector to a pose, IK solved for us
    * `gripper.open()` / `gripper.close()`
      * driven by `hand_closed`
    * `go_to_home_pose()`
      * returns the arm to its home position

### Simulation

We want to use the simulator made by Trossen Robotics that runs in ROS Gazebo to test our code before running it on the real arm. This is so that we can verify our code works and won't damage the arm or move in a way that could be unsafe, as well as allowing us to test code while other teams are using the arm.

### Camera System

To capture video feed of the user's hand, we will be using a RealSense D435 parallel stereo camera. We will perform intrinsic calibration with [OpenCV's camera calibration code](https://docs.opencv.org/4.13.0/dc/dbb/tutorial_py_calibration.html), and perform extrinsic calibration (depth estimation) by template matching and calculating similarity.

We are considering either mounting the camera on a frame so it points downwards onto a table, or having it point horizontally at the user.

### Project Goals

#### Updated MVP and Stretch Goals

Our MVP remains the same from our initial proposal, which is to get the robot arm to match human movements using computer vision to a reasonable degree of precision, enough to consistently pick up and move basic objects.

Our primary stretch goal is to improve precision to perform more complex tasks, like playing an Operation-style game or assembling a sandwich.

#### Milestone 2 Plan

For Milestone 2, we intend to have our MVP working in simulation, with our program reliably identifying a user's hand position and using inverse kinematics to recreate that position with the simulated WidowX arm.

#### Considerations and Challenges

Some risks to reaching this milestone include:
* Compatibility: The simulator uses an older version of Ubuntu and different ROS distributions
* The physical robot arm cannot lift very high
* Latency

---

## Milestone 2

### Progress Update

We were able to complete our camera system entirely on schedule and will most likely be able to complete or start on our stretch goal. We have found that a lot of the code that we predicted we would have to write is already made for us, built into the robot arm or camera. We were unable to get the IK working on the robot arm due to difficulty connecting to the robot. We will be able to easily remedy this as once we are connected to the robot, we will be able to use the built-in IK from the robot arm.

We originally planned to use 2 cameras for our stereo setup, but we ended up using the Realsense D435. This camera has 1 RGB camera and 2 IR sensors used to determine depth. This ended up being much easier than our original plan, as the pyrealsense2 wrapper gives us a depth stream that we can align with the RGB images.

### Initializing Hand Tracker

The hand tracker system works within the Hand Tracker Node, which is initialized and spun up on program startup. In its `__init__()` function, it loads each necessary parameter from the `params.yaml` file and assigns them as class variables. It creates the Cv bridge, and subscribes to the `camera_info` to read the camera properties (the K matrix and screen dimensions) directly from the RealSense, and assigns them as class variables as well. It then defines the smoothing filter, camera subscribers, the time synchronizer, which ensures that the rgb and depth frames are taken from the same timestamp, and the hand position/state publishers.

### Receiving a Matched Frame

When a matched rgb/depth frame pair is received, the `on_frames()` function is run. This takes the rgb and depth frames from the camera subscribers, runs the `get_3d_hand_location` on them, and then transforms this location from the camera frame into the world frame with the `camera_to_world_frame` function. This location is then smoothed with the OneEuro filter (see below), and the location is published as a `PointStamped` message to `/hand/pose`.

### Finding Hand Location with Mediapipe and Depth Reading

Given the rgb frame, depth frame, and a timestamp, the `get_3d_hand_location()` function computes the 3d location of the hand in the camera frame. First, the mediapipe instance is run on the rgb frame, which identifies the set of 21 hand landmarks corresponding to different parts of the hand. If no hand is found in the image, the frame is skipped, and returns `None`. The function `find_hand_center()` then takes the average of 5 landmarks corresponding to the wrist and the base knuckles of each finger, which estimates the center of the hand. This gives us (u,v), the 2d pixel coordinates of the hand center.

We then run the `get_depth_sample()` function on these (u,v) coordinates. The depth image provided by Realsense provides a depth value for every pixel, which is aligned with the rgb image. Because a single pixel's depth is likely to be inaccurate, we take a sample window of the pixels surrounding (u,v), then take the median value of the pixel depth in that sample to get an estimate for the depth at that location. Using the camera intrinsics obtained on initialization, we convert the pixel coordinates (u,v) into physical coordinates, then combine with the sampled depth value to get the (X,Y,Z) location of the hand.

### Smoothing Filter

Because the hand location as detected by mediapipe will jitter slightly, a smoothing filter is needed to prevent the robot arm from trying to copy this jitter, which would lead to an unsteady hand and excessive wear on the motors. A standard low-pass filter on the hand location eliminates jitter when the hand is still, but causes significant lag when the hand is moving. Here, we use a One Euro filter, which dynamically adjusts cutoff frequency based on the hand's speed, to solve this issue. We use the python `OneEuroFilter` library, and a simple wrapper integrated with the Hand Tracker Node, to use this function.

<video src="docs/Video.mp4" width="640" height="360" controls></video>

### Flow

* Initialize function, parameters, subscribers, etc.
* On matched RGB/Depth frame pair:
  * `on_frames`
    * `get_3d_hand_location`
      * Find landmarks with Mediapipe
      * `find_hand_center`
      * `get_depth_sample`
      * Return (X,Y,Z)
    * `camera_to_world_frame`
    * OneEuro Filter
    * Publish Location

### Docker Issues

We have faced a lot of issues while trying to set up the docker that allows us to control and simulate the WidowX-200 arm. The documentation and code is not up to date and so we are going to keep trying for a few days and attempt to use Distrobox so that we can run it in ubuntu 22.02 with ROS2 Noetic as it is the last supported version the docker was made to work with. If we are unable to get this setup by the 9th we plan to pivot to using the simulator for the WidowX-AI arm which runs natively in ROS2 Gazebo, and only put more time into getting the physical arm connected once we have everything else working.

### Updated Timeline

Goals for completing the project by demo day:
* Docker working by Dec 9 or pivot to a gazebo sim of a similar arm
* IK working Dec 10
* Hand tracking -> IK on the arm by Dec 11
* Arm can complete a simple task by demo day