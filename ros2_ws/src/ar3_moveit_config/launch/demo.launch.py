"""Try MoveIt without hardware: robot_state_publisher + fake_arm_node + move_group + RViz.

    ros2 launch ar3_moveit_config demo.launch.py

fake_arm_node runs trajectories through the same SEG planner as the real driver.
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

sys.path.insert(0, os.path.dirname(__file__))
from moveit_launch_common import robot_description_param  # noqa: E402


def generate_launch_description():
    return LaunchDescription([
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[robot_description_param()]),
        Node(package="pbl6_driver", executable="fake_arm_node", output="screen"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("ar3_moveit_config"), "launch",
                                  "moveit.launch.py"]))),
    ])
