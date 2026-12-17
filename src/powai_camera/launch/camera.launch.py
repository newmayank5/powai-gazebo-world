"""Publishes /uav/camera/image, /uav/camera/camera_info, /uav/depth/image and /uav/imu."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory('powai_camera'), 'config', 'camera_bridge.yaml')
    return LaunchDescription([
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='camera_bridge',
             output='screen', parameters=[{'config_file': config}]),
    ])
