"""Hiển thị AR3 trong rviz2, kéo các khớp bằng joint_state_publisher_gui.

    ros2 launch ar3_description display.launch.py
    ros2 launch ar3_description display.launch.py gui:=false
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare("ar3_description")
    gui = LaunchConfiguration("gui")
    tf_prefix = LaunchConfiguration("tf_prefix")

    robot_description = ParameterValue(
        Command([
            PathJoinSubstitution([FindExecutable(name="xacro")]), " ",
            PathJoinSubstitution([pkg, "urdf", "ar3.urdf.xacro"]), " ",
            "tf_prefix:=", tf_prefix,
        ]),
        value_type=str,
    )

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true",
                              description="Bật cửa sổ kéo khớp joint_state_publisher_gui"),
        DeclareLaunchArgument("tf_prefix", default_value=""),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description}],
        ),
        Node(
            package="joint_state_publisher_gui",
            executable="joint_state_publisher_gui",
            condition=IfCondition(gui),
        ),
        Node(
            package="joint_state_publisher",
            executable="joint_state_publisher",
            condition=UnlessCondition(gui),
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", PathJoinSubstitution([pkg, "rviz", "display.rviz"])],
        ),
    ])
