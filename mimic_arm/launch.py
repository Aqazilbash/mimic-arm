""" This file starts the program, launching all individual nodes
AI Disclaimer: Claude was used to assist with creating this launch file
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():

    # find config files
    pkg_share = get_package_share_directory('mimic_arm')
    default_params = os.path.join(pkg_share, 'config', 'params.yaml')
    default_calib = os.path.join(pkg_share, 'config', 'stereo_calibration.npz')

    # launch arguments, and defaults
    params_file = LaunchConfiguration('params_file')
    calibration_file = LaunchConfiguration('calibration_file')
    use_cameras = LaunchConfiguration('use_cameras')

    args = [
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='YAML file with node parameters'),
        DeclareLaunchArgument('calibration_file', default_value=default_calib,
                              description='Saved stereo + world calibration'),
        DeclareLaunchArgument('use_cameras', default_value='false',
                              description='Start camera driver nodes from this launch file'),
    ]

    # camera drivers, need to adjust these to hardware
    cam_left = Node(
        package='usb_cam', executable='usb_cam_node_exe', name='cam_left',
        namespace='stereo/left',
        parameters=[{'video_device': '/dev/video0',
                     'image_width': 1280, 'image_height': 720,
                     'framerate': 30.0}],
        condition=IfCondition(use_cameras),
    )
    cam_right = Node(
        package='usb_cam', executable='usb_cam_node_exe', name='cam_right',
        namespace='stereo/right',
        parameters=[{'video_device': '/dev/video2',
                     'image_width': 1280, 'image_height': 720,
                     'framerate': 30.0}],
        condition=IfCondition(use_cameras),
    )
    
    # hand tracker node
    hand_tracker = Node(
        package='mimic_arm',
        executable='hand_tracker',
        name='hand_tracker',            # must match the top-level key in params.yaml
        output='screen',
        parameters=[params_file, {'calibration_file': calibration_file}],
        remappings=[
            ('/stereo/left/image_raw', '/stereo/left/image_raw'),
            ('/stereo/right/image_raw', '/stereo/right/image_raw'),
        ],
    )

    # arm controller node
    arm_controller = Node(
        package='mimic_arm',
        executable='arm_controller',
        name='arm_controller',
        output='screen',
        parameters=[params_file],
    )

    return LaunchDescription(args + [cam_left, cam_right, hand_tracker, arm_controller])
