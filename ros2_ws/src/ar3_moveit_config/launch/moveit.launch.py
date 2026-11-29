"""move_group + RViz for the 5-joint AR3. Adapted from annin_ar4_moveit_config (MIT).

Needs something serving /arm_controller/follow_joint_trajectory and /joint_states:
see demo.launch.py (fake arm) and robot.launch.py (real robot).
"""
import os
import sys

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile
from launch_ros.substitutions import FindPackageShare

sys.path.insert(0, os.path.dirname(__file__))
from moveit_launch_common import robot_description_param  # noqa: E402

PKG = "ar3_moveit_config"


def load_yaml(package, rel):
    with open(os.path.join(get_package_share_directory(package), rel), "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_rviz = LaunchConfiguration("rviz")

    robot_description = robot_description_param()
    with open(os.path.join(get_package_share_directory(PKG), "config", "ar3.srdf"), "r",
              encoding="utf-8") as f:
        robot_description_semantic = {"robot_description_semantic": f.read()}
    kinematics = {"robot_description_kinematics": load_yaml(PKG, "config/kinematics.yaml")}
    joint_limits = ParameterFile(
        PathJoinSubstitution([FindPackageShare(PKG), "config", "joint_limits.yaml"]))
    planning = {
        "default_planning_pipeline": "ompl",
        "planning_pipelines": ["ompl"],
        # Humble format: planning_plugin + request_adapters string (AR4 humble branch)
        "ompl": load_yaml(PKG, "config/ompl_planning.yaml"),
    }
    controllers = ParameterFile(
        PathJoinSubstitution([FindPackageShare(PKG), "config", "moveit_controllers.yaml"]))
    execution = {
        "moveit_controller_manager":
            "moveit_simple_controller_manager/MoveItSimpleControllerManager",
        "moveit_manage_controllers": False,
        # The driver may slow a trajectory down to respect firmware vmax/amax and
        # waits for EV,DONE from both boards, so allow generous durations. GUESS.
        "trajectory_execution.allowed_execution_duration_scaling": 3.0,
        "trajectory_execution.allowed_goal_duration_margin": 2.0,
        # Driver itself rejects starts more than 2 deg away; Mega joints are open loop.
        "trajectory_execution.allowed_start_tolerance": 0.035,
    }
    scene = {
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
        "publish_robot_description_semantic": True,
    }

    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[robot_description, robot_description_semantic, kinematics, joint_limits,
                    planning, execution, controllers, scene, {"use_sim_time": use_sim_time}],
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        output="log",
        arguments=["-d", PathJoinSubstitution([FindPackageShare(PKG), "rviz", "moveit.rviz"])],
        parameters=[robot_description, robot_description_semantic, kinematics, planning,
                    {"use_sim_time": use_sim_time}],
        condition=IfCondition(use_rviz),
    )
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="true"),
        move_group,
        rviz,
    ])
