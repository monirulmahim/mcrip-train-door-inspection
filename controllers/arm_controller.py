"""
Sends joint positions to the UR5e.

There's no MoveIt here on purpose - we just publish a one-point trajectory to
the controller the UR driver starts, and the controller interpolates from
wherever the arm is now. Simple, and fast enough for fixed inspection poses.
"""

import math

import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


# Small moves keep the 1.4 s we tuned on the robot. Big moves get stretched so
# no joint goes faster than MAX_JOINT_SPEED_DEG. Before this, every move got
# 1.4 s, and the swing from the bolt poses to the rust poses ran wrist 2 at
# about 130 deg/s right next to the train.
MIN_MOVE_TIME = 1.4          # seconds
MAX_JOINT_SPEED_DEG = 60.0   # deg/s, well under the UR5e limit

# We don't know where the arm is when the script starts, so the very first
# move gets a slow, safe duration. main.py waits 5 s after it anyway.
FIRST_MOVE_TIME = 4.0


class ArmController(Node):

    def __init__(self):
        super().__init__('arm_controller')

        # "scaled" means it follows the speed slider on the teach pendant,
        # so turning that down slows every move without touching code.
        self.arm_pub = self.create_publisher(
            JointTrajectory,
            '/scaled_joint_trajectory_controller/joint_trajectory',
            10
        )

        # Last pose we sent, so the next move knows how far it has to go.
        self.last_pose = None

    def move_time_for(self, pose):
        """How long the move to `pose` should take, in seconds."""
        if self.last_pose is None:
            return FIRST_MOVE_TIME

        biggest_change = max(
            abs(math.degrees(new - old))
            for new, old in zip(pose, self.last_pose)
        )

        return max(MIN_MOVE_TIME, biggest_change / MAX_JOINT_SPEED_DEG)

    def move_arm(self, pose):
        """Move to `pose` - six joint angles in radians, base to wrist 3.

        Returns straight away with the number of seconds the move will take.
        It doesn't wait for the arm, so the caller should sleep at least
        that long before trusting the camera view.
        """

        move_time = self.move_time_for(pose)

        msg = JointTrajectory()

        # Order has to match the pose lists in positions/arm_poses.py.
        msg.joint_names = [
            'shoulder_pan_joint',
            'shoulder_lift_joint',
            'elbow_joint',
            'wrist_1_joint',
            'wrist_2_joint',
            'wrist_3_joint'
        ]

        point = JointTrajectoryPoint()
        point.positions = list(pose)

        # Split the time into whole seconds + nanoseconds for the message.
        point.time_from_start.sec = int(move_time)
        point.time_from_start.nanosec = int((move_time - int(move_time)) * 1e9)

        msg.points.append(point)

        self.arm_pub.publish(msg)
        self.get_logger().info(
            f"Arm moving to pose over {move_time:.1f} s: {pose}"
        )

        self.last_pose = list(pose)

        return move_time
