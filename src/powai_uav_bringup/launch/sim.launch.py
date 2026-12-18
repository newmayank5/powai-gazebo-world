"""Camera and vehicle topics between Gazebo and ROS 2, plus the target in track mode.

Gazebo must already be running. The detector, planner and flight programs are
started separately (run_uav.cmd) so that their messages can be seen.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('powai_uav_bringup')
    camera = os.path.join(get_package_share_directory('powai_camera'), 'launch', 'camera.launch.py')
    demo = LaunchConfiguration('demo')
    return LaunchDescription([
        DeclareLaunchArgument('demo', default_value='fly'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(camera)),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': os.path.join(share, 'config', 'bridge.yaml')}]),
        Node(package='powai_detector', executable='chase_camera'),
        Node(package='powai_uav_bringup', executable='target_mover',
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(PythonExpression(["'", demo, "' == 'track'"]))),
    ])
