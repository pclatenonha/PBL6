"""Driver node + trajectory execution (FollowJointTrajectory, home/stop/estop, /collision).

`ros2 run pbl6_driver control_node` runs the read-only driver from driver_node.py
with TrajectoryExecutor attached. Use plain `driver_node` to only watch the robot.
"""
import rclpy
from rclpy.executors import MultiThreadedExecutor

from .driver_node import Pbl6Driver
from .trajectory_action import TrajectoryExecutor


def main(args=None):
    rclpy.init(args=args)
    node = Pbl6Driver()
    TrajectoryExecutor(node)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
