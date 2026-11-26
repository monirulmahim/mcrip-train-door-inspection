"""
Standalone arm test - sends the UR5e to one pose and stops.

This was the first version of arm_controller.py, from before main.py.
Handy for checking the UR driver is listening without running the whole
inspection.

    python3 tests/arm_controller.py

It used to send the UR "L" pose, which has the base joint at 0 deg. Every
pose we actually use sits at around 210 deg, so on the robot that test swung
the whole arm round by about 210 deg in 3 seconds. It now goes to armed_pose
instead, which is where the arm normally sits while driving.
"""

# This lives in tests/, but it imports from controllers/ and positions/,
# so put the project root on the import path. That way
# "python3 tests/<file>.py" works from anywhere.
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from positions.arm_poses import armed_pose


class ArmController(Node):

    def __init__(self):

        super().__init__('arm_controller')

        self.arm_pub = self.create_publisher(
            JointTrajectory,
            '/scaled_joint_trajectory_controller/joint_trajectory',
            10
        )

        # Wait a second before sending, so the publisher has time to connect
        # to the controller. Publishing straight away often gets dropped.
        self.timer = self.create_timer(1.0, self.move_arm)
        self.sent = False

    def move_arm(self):

        # The timer keeps firing every second - only send the pose once.
        if self.sent:
            return

        msg = JointTrajectory()

        msg.joint_names = [
            'shoulder_pan_joint',
            'shoulder_lift_joint',
            'elbow_joint',
            'wrist_1_joint',
            'wrist_2_joint',
            'wrist_3_joint'
        ]

        point = JointTrajectoryPoint()

        # Same pose main.py drives with. 5 s is slow on purpose, because we
        # don't know where the arm starts.
        point.positions = list(armed_pose)

        point.time_from_start.sec = 5

        msg.points.append(point)

        self.arm_pub.publish(msg)

        self.get_logger().info("Arm moving to pose...")

        self.sent = True


def main():

    rclpy.init()

    node = ArmController()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
