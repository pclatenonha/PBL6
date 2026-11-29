"""Helpers shared by the launch files in this folder."""
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def robot_description_param():
    xacro_file = PathJoinSubstitution([FindPackageShare("ar3_description"), "urdf", "ar3.urdf.xacro"])
    content = Command([PathJoinSubstitution([FindExecutable(name="xacro")]), " ", xacro_file])
    return {"robot_description": ParameterValue(content, value_type=str)}
