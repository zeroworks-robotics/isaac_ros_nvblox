#!/usr/bin/env python3
"""nvblox local-costmap bringup for the CoNA Ranger Mini V3.

Feeds the 5 Orbbec Gemini 335Lg GMSL depth streams and the RoboSense AIRY
LiDAR into nvblox, and publishes a 2D ESDF slice usable as a local costmap.

Outputs
  /nvblox_node/static_occupancy_grid   nav_msgs/OccupancyGrid       <- direct to a planner
  /nvblox_node/static_map_slice        nvblox_msgs/DistanceMapSlice <- Nav2 costmap layer
  /nvblox_node/static_esdf_pointcloud  sensor_msgs/PointCloud2      <- debug
  /nvblox_node/mesh                    nvblox_msgs/Mesh             <- debug

Usage
  ros2 launch nvblox_cona nvblox_cona.launch.py
  ros2 launch nvblox_cona nvblox_cona.launch.py use_color:=True
  ros2 launch nvblox_cona nvblox_cona.launch.py use_lidar:=False
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# nvblox camera slot -> robot camera namespace.
# Slot order is arbitrary; it only has to be stable.
# Five slots requires the kMaxNumCameras=5 patch in nvblox_ros; stock
# nvblox_ros 3.2 aborts at startup with more than four.
CAMERAS = [
    ('camera_0', 'camera_frontRGBD'),   # level, faces forward
    ('camera_1', 'camera_fdownRGBD'),   # pitched 55 deg down, near-field ground
    ('camera_2', 'camera_leftRGBD'),    # yaw +72 deg, pitched 20 deg down
    ('camera_3', 'camera_rightRGBD'),   # yaw -72 deg, pitched 20 deg down
    ('camera_4', 'camera_rearRGBD'),    # yaw 180 deg, pitched 55 deg down
]

LIDAR_TOPIC = '/rslidar_points'

PKG_SHARE = get_package_share_directory('nvblox_cona')
DEFAULT_CONFIG = os.path.join(PKG_SHARE, 'config', 'nvblox_cona_lidar.yaml')


def generate_launch_description():
    args = [
        DeclareLaunchArgument(
            'config', default_value=DEFAULT_CONFIG,
            description='nvblox parameter file.'),
        DeclareLaunchArgument(
            'use_lidar', default_value='True',
            description='Integrate the RoboSense AIRY. Recommended: it costs '
                        'no measurable rate and cuts unknown space within 1 m '
                        'of the robot from 43% to 4%. Requires the '
                        'pointcloud_conversions patch in nvblox_ros; without '
                        'it the LiDAR halves every rate.'),
        DeclareLaunchArgument(
            'use_color', default_value='False',
            description='Integrate color. Not needed for the costmap; '
                        'enable for a colorized 3D mesh.'),
        DeclareLaunchArgument(
            'lidar_topic', default_value=LIDAR_TOPIC,
            description='PointCloud2 topic feeding nvblox when use_lidar is true.'),
        DeclareLaunchArgument(
            'log_level', default_value='info',
            description='Logger level for nvblox_node.'),
    ]

    remappings = []
    for slot, ns in CAMERAS:
        remappings += [
            (f'{slot}/depth/image', f'/{ns}/depth/image_raw'),
            (f'{slot}/depth/camera_info', f'/{ns}/depth/camera_info'),
            (f'{slot}/color/image', f'/{ns}/color/image_raw'),
            (f'{slot}/color/camera_info', f'/{ns}/color/camera_info'),
        ]
    remappings.append(('pointcloud', LaunchConfiguration('lidar_topic')))

    nvblox_node = Node(
        package='nvblox_ros',
        executable='nvblox_node',
        name='nvblox_node',
        output='screen',
        arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')],
        parameters=[
            LaunchConfiguration('config'),
            {
                # value_type=bool is required: a bare LaunchConfiguration would
                # be passed as the *string* "False" and rejected by the node,
                # which declares these as booleans.
                'use_lidar': ParameterValue(
                    LaunchConfiguration('use_lidar'), value_type=bool),
                'use_color': ParameterValue(
                    LaunchConfiguration('use_color'), value_type=bool),
            },
        ],
        remappings=remappings,
    )

    return LaunchDescription(args + [nvblox_node])
