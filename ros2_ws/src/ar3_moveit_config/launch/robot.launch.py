"""Real robot: robot_state_publisher + pbl6_driver control_node + move_group + RViz.

    ros2 launch ar3_moveit_config robot.launch.py driver_params:=/path/to/pbl6_driver.yaml

Before planning: start J2 (CAL, CALENC or ECAL, FOC, HOMESET) as with the GUI, then
    ros2 service call /home std_srvs/srv/Trigger      (homes J1, J3, J5, J6)
Stop:  ros2 service call /stop std_srvs/srv/Trigger   (software only, keep the E-stop at hand)
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

sys.path.insert(0, os.path.dirname(__file__))
from moveit_launch_common import robot_description_param  # noqa: E402


def _driver(context):
    params_file = LaunchConfiguration("driver_params").perform(context)
    params = [params_file] if params_file else []
    return [Node(package="pbl6_driver", executable="control_node", name="pbl6_driver",
                 output="screen", parameters=params)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("driver_params", default_value="",
                              description="YAML with pbl6_driver parameters (serial ports, limits)"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[robot_description_param()]),
        OpaqueFunction(function=_driver),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("ar3_moveit_config"), "launch",
                                  "moveit.launch.py"]))),
    ])
