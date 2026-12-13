# mimic-arm
### Alexander Qazilbash, Liam Brennan, Maddy Fahey, Ophelia Lonzo, Pepper Wang

## Overview

The goal of this project was to use hand movement and gestures to control a robot arm to do simple tasks. 

## Implementation

### Camera

We used a RealSense D345 depth camera, which includes a camera and two IR distance sensors to create a depth map along with a color frame. 

![Color and depth output from RealSense camera](media/camera_output.png)

### MediaPipe hand tracking

wow wow yippeee it make landmarks

### One Euro filter

Because the hand position will be used to control a robot arm, we want to smooth the motion between frames to avoid jitter. Using a standard low pass filter would reduce jitter, but it would also cause delay during faster movements. We decided to use a One Euro filter, which dynamically adjusts cutoff frequency based on the hand's speed, to solve this issue.

include some visuals here maybe

### Integration

Our `hand_tracker_node` takes input from the camera and uses it to calculate a hand location (as a point in 3D space) and detect whether the hand is closed or open. Whenever it receives a valid pair of a color frame and a depth frame, it does the following:

- uses MediaPipe to detect landmarks if there is a hand in frame
- uses the positions of the landmarks relative to each other to evaluate whether the hand is open or closed
- calculates the location of the center of the hand by averaging the locations of a certain set of hand landmarks
- using the center position that was found, gets a depth value using the median depth of the pixels surrounding the center
- converts location from camera frame to world frame
- uses the one Euro filter to smooth movement
- publishes the smoothed hand location to a topic as a Point, and publishes whether the hand is open or closed as a boolean value.



