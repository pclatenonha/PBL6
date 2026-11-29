"""Start pbl6_driver. Args: stm32_port, mega_port, sim:=true (also starts the pty fake robot)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('pbl6_driver'), 'config', 'driver.yaml')
    sim = LaunchConfiguration('sim')
    stm32_port = PythonExpression(["'/tmp/pbl6_stm32' if '", sim, "' == 'true' else '",
                                   LaunchConfiguration('stm32_port'), "'"])
    mega_port = PythonExpression(["'/tmp/pbl6_mega' if '", sim, "' == 'true' else '",
                                  LaunchConfiguration('mega_port'), "'"])
    driver_args = dict(
        package='pbl6_driver', executable='driver_node', name='pbl6_driver', output='screen',
        parameters=[cfg, {'stm32_port': stm32_port, 'mega_port': mega_port,
                          'joint_map_file': LaunchConfiguration('joint_map_file'),
                          'mega_boot_delay': PythonExpression(
                              ["0.2 if '", sim, "' == 'true' else 2.0"])}],
    )
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='false'),
        DeclareLaunchArgument('stm32_port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('mega_port', default_value='/dev/ttyACM1'),
        DeclareLaunchArgument('joint_map_file', default_value=''),
        ExecuteProcess(cmd=['ros2', 'run', 'pbl6_driver', 'sim_robot'], output='screen',
                       condition=IfCondition(sim)),
        # give the sim a moment to create the pty symlinks
        TimerAction(period=1.0, actions=[Node(**driver_args)], condition=IfCondition(sim)),
        Node(**driver_args, condition=UnlessCondition(sim)),
    ])
