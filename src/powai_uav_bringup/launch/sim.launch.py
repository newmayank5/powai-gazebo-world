"""Bridge topics between Gazebo and ROS 2, and fly the target drone.

Gazebo must already be running with powai_uav.sdf. The drone's own node (tracker
or square_demo) is started separately so that its messages show in the terminal.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('powai_uav_bringup')
    demo = LaunchConfiguration('demo')
    return LaunchDescription([
        DeclareLaunchArgument('demo', default_value='fly'),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': os.path.join(share, 'config', 'bridge.yaml')}]),
        Node(package='powai_tracking', executable='target_mover',
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(PythonExpression(["'", demo, "' == 'track'"]))),
    ])
