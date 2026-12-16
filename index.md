# Mimic Arm

Team: Alex Qazilbash, Pepper Wang, Liam Brennan, Ophelia Lonzo, Maddy Fahey

---

## Final Project

### Overview
The goal of this project is to allow a person to use their own hand movement to teleoperate a robot arm. A camera detects the user’s hand location with machine vision, and the robot arm mimics this state through inverse kinematics. By opening and closing one’s hand, one can open or close the robot’s end effector. This system provides a natural, intuitive way to control a robot arm in real time.
#### Contributors
Alexander Qazilbash, Liam Brennan, Maddy Fahey, Ophelia Lonzo, Pepper Wang
#### Demo

[![Demo video of mimic arm](https://img.youtube.com/vi/ivDGblXTycs/hqdefault.jpg)](https://www.youtube.com/embed/ivDGblXTycs)

### System architecture
#### Camera
We used a RealSense D345 depth camera, which includes a camera and two IR distance sensors to create a depth map along with a color frame. This provides us a simpler way to determine the 3d location of an object, as providing the depth value with IR saves us from requiring stereo calculations to determine depth. We use a simple mounting system in which the camera is fastened to a 3D-printed housing fixture attached to a pole, and faces the user.

![Color and depth output from RealSense camera](media/camera_output.png)

#### Hand Tracking

Our `hand_tracker_node` file takes input from the camera and uses it to calculate a hand location (as a point in 3D space) and detect whether the hand is closed or open. Whenever it receives a valid time-synchronized pair of a color frame and a depth frame, it does the following:

* If there is a hand in frame, uses MediaPipe to detect the set of hand landmarks (locations of specific points on the hand)
* Evaluate whether the hand is open or closed (see MediaPipe section)
* Calculates the location of the center of the hand by averaging the locations of a set of hand landmarks (the knuckle of the four fingers besides the thumb, and the wrist)
* Using the center position that was found, gets a depth value by taking a window of pixels around that center location, then taking the median pixel depth value of this window on the depth map provided by the RealSense
* Converts location from camera frame to world frame using the specified transformation matrices R_wc and t_wc
* Checks for implausibly high jumps, and uses the OneEuro filter to smooth movement
* Publishes the smoothed hand location to a topic as a PointStamped, and publishes whether the hand is open or closed as a boolean value

#### MediaPipe
Mediapipe is an open-source image recognition framework created by Google that uses a pre-trained deep learning model to track hands. Its palm-detection model identifies the bounding box of the hand in the current frame and localizes the hand in the next frame to reduce runtime. Mediapipe then uses the location of the palm as an input to a secondary model that identifies the hand’s structure, which is represented as 21 discrete points, as shown below.

![Diagram of MediaPipe landmarks](media/image.png)
Fig. 2: The 21 hand landmarks returned by MediaPipe’s Hand Landmarker. Point 0 is the wrist, and points 4, 8, 12, 16, and 20 are the fingertips.

Our program loads these two models from a pre-trained file, hand_landmarker.task, which is downloaded automatically the first time the program runs. It is created in video mode, so that an image and timestamp can be sent to the landmarker in each webcam frame, returning the 21 landmarks per hand and a mirror-corrected label to distinguish left and right. 

Using the relative positioning of each of these points, our program is able to identify when a hand is open or closed based on whether its fingers are extended or not. The function finger_states takes in the points for a hand in a given frame, then for each finger, checks if the tip of the finger is further from the wrist than its middle joint. If it is, it returns that finger as extended. For example, if the distance between point 8 and point 0 is greater than the distance between point 6 and point 0, the index finger is extended, otherwise, it is curled. The exception of this is the thumb, which unlike the other fingers, closes to the side. For this, the program checks the distance to the base of the pinky instead.
#### One Euro filter
Because the hand location detected by MediaPipe will fluctuate very slightly, a smoothing filter is needed to prevent the robot arm from trying to constantly copy these fluctuations, which would lead to an unsteady hand and excessive wear on the motors. A standard low-pass filter on the hand location eliminates jitter when the hand is still, but causes significant lag when the hand is moving. To solve this issue, we use a One Euro filter, which dynamically adjusts cutoff frequency based on the hand's speed. We use the OneEuroFilter Python library, which contains the formulas needed, and a simple wrapper file to pass in the tuning parameters. We looked into similar applications
#### Arm Integration
Our arm controller node subscribes to the two topics published by the hand tracker node, the hand location and the hand state, and uses them to control a Trossen WidowX 250 6DOF robot arm. It runs in a Docker container with ROS 2 Humble, to be able to run the Interbotix arm software, and communicates with the hand tracker using ROS 2. The node first converts the hand location into a target location for the end effector by subtracting a resting hand position, rotating it so the arm mirrors the user, and scaling it. The target is then clamped to a safe workspace box so the arm can never hit the table or reach past its limits. Every 50 ms, the node moves its commanded position a small step toward the target, which keeps the motion smooth even if the hand location jumps, and passes it to the inverse kinematics function to move the arm. If no hand location has been received for half a second, such as when the hand leaves the camera's view, the arm holds still. The node also opens or closes the end effector whenever the hand state changes.
#### Inverse Kinematics
To find the joint angles needed to reach a target location, we used the built-in inverse kinematics function from the Interbotix arm API, set_ee_pose_components. It solves the problem numerically using the Newton–Raphson method. Starting from a guess for the joint angles, it calculates where the end effector would end up, compares that to the target, and adjusts the joint angles until the two match. We pass in the previous solution as the starting guess, which makes it converge quickly and prevents the arm from suddenly flipping into a different pose that reaches the same point. Before moving, the function checks that every joint is within its limits and won't move too fast. It then sends the joint angles to the motors, which move smoothly to the new position over a short set time.

### Reflection
#### System Evaluation
Integrating the computer vision and physical robot arm components of this project proved difficult. When initially attempting to run the program all together, the arm would not move at all. We debugged this by isolating each component and testing if it worked on its own, echoing the hand pose topic to test mediapipe, and attempting to manually teleoperate the arm with keyboard controls. 

Once we were able to get the program running and the arm connected properly, the system worked surprisingly well on the first test, with fairly responsive movement and accuracy. We did not end up needing to tune our smoothing parameters at all. One issue we did run into was the camera height and corresponding relative frame, which was at a somewhat unnatural position for someone to hold their hand up to. The post the camera was attached to would also get in the way of the arm, where the arm would collide with the post if it tried to go too far. We moved the post to the opposite end of the robot mount, and lowered the camera further down on the post, adjusting the relative camera-to-world transformation matrices accordingly. This resolved both issues.

To test our system, we placed a number of wooden blocks around the arm’s work space. With some practice, we (and other students/faculty who tested the project) were able to pick up a block, move it around, and put it back down. We were even able to pick up a block off the top of a small bottle, the cap no wider than the block itself, move it around, and then place it down on the cap. We also attempted to draw using the arm by placing a marker within the end effector and providing a sheet of paper. While the arm could mark dots on the paper consistently, the end effector grip was not strong enough to draw lines without the marker slipping.
#### Possible Improvements
To detect the hand’s coordinates, the find_hand_center function in the hand tracker node averages the location of the wrist and the four first knuckle landmarks (0, 5, 9, 13, 17). This works as intended when the user has a flat palm parallel to the camera, but when the user closes their hand, their fingers tend to move forward slightly. This often results in the arm nudging forward when attempting to grab an object, which is frustrating to the user for precise tasks. Ways to mitigate unintended movement might include locking the hand’s coordinates when grabbing or basing coordinates off of solely the wrist landmark. 

With further tuning, we may be able to increase the area that the end effector can reach. Currently, the arm cannot reach down far enough to pick items directly off of the table surface, which limits the tasks we can demonstrate. The RealSense camera has a limited field of vision, so we could experiment with camera angle, height, and frame origin to maximize the camera’s capabilities. The user’s hand also reads as closed when the hand tilts parallel to the floor, which happened frequently when attempting to lower the robot arm. Improving the responsive area and raising the camera mount would make it less likely for a user to end up in this position. 

When testing in a crowded room, the hand tracker would sometimes detect other hands unintentionally. Lowering the readable depth would help cut down on noise when a clear background isn’t available, but further improvement might include an additional action to start detection, or stopping detection for abnormal movement. It would also occasionally detect the user’s opposite hand; we could try having the system be controlled by only left hands or only right hands, but this may be covered under fixes for hand detection of other people.
#### Individual Reflections
Ophelia: I worked mainly on Inverse Kinematics and arm control. I used the built in Interbotix API for the Inverse Kinematics, which made implementing the inverse kinematics very easy, as I did not need as much tedious math as we expected. This gave me more time to work the arm control, which was mostly safety stuff like keeping within certain boundaries, and making sure it did not move too fast. Overall this project was very interesting and taught me a lot about using robotic arms. 

Liam: I spent the beginning of the project trying to get the docker to connect to the arm setup, due to a number of factors including my ubuntu install not being perfectly configured, and the docker project no longer being supported on newer versions of Ubuntu I was unable to get it set up. I pivoted to setting up a simulator for the arm, I got a model of the arm into ROS2 Gazebo that had moving joints even though they were not set up as ROS2 topics. Even though I spent a lot of time fiddling with the docker setup, I still got to work towards my goal of getting more experienced with using simulators and enjoyed that aspect of this project.

Alex: I wrote the hand tracker node, which reads the camera inputs and determines the hand location in 3d space, as well as whether it is open or closed, and publishes these topics for the robot arm to read. This was a solid continuation of my work with Mediapipe and computer vision from my previous project, and I learned a lot about 3D image triangulation. I ended up writing a lot of extra code that I didn’t need, assuming that the RealSense system was simply a dual stereo camera, when it was in reality a RGB camera with a depth sensor. This meant the necessary code ended up being simpler, but much of the code I wrote was obsolete. I now better understand the importance of making sure you fully understand all your hardware equipment before writing software for future projects. 

Pepper: I worked on setting up and interfacing with the RealSense camera – there were a lot of problems with it at first, many of which ended up being solved by using the correct cable. I wrote code to read color and depth frames from the camera, most of which did not end up getting used in the final product, but it was good practice for using ROS (which I did not do in project 3).

Maddy: I primarily worked on the physical camera system, particularly creating the mount and iteration on how the user interaction should work. This integration portion aligned well with my broader career interests, and I was able to better understand the practicality of similar technologies. 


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
