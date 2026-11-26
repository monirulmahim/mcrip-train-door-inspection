"""
Drives the Husarion Panther base by publishing velocity commands.

Every message is a "go at this speed" command, not "go this far", so the
caller has to keep publishing inside a loop. If the messages stop, the
Panther driver times out and stops the wheels on its own.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import time


class PantherController(Node):

    def __init__(self):

        super().__init__('panther_controller')

        self.pub = self.create_publisher(
            Twist,
            '/panther/cmd_vel',
            10
        )

        # Default speeds for the simple helpers below (m/s and rad/s).
        # main.py mostly uses move() with its own speeds instead.
        self.forward_speed = 0.4
        self.turn_speed = 0.4

    def stop(self):
        # An empty Twist is all zeros, i.e. stop.
        msg = Twist()
        self.pub.publish(msg)

    def move_forward(self):
        msg = Twist()
        msg.linear.x = self.forward_speed
        self.pub.publish(msg)

    def move_back(self, distance):
        """Reverse roughly `distance` metres.

        This is timed, not measured - distance / speed seconds of reversing.
        No odometry and no LiDAR check behind, so it's an estimate and it
        won't stop for anything in the way.
        """
        speed = 0.4
        move_time = distance / speed

        msg = Twist()
        msg.linear.x = -speed

        start_time = time.time()

        # Keep re-sending the command, otherwise the driver times out.
        while time.time() - start_time < move_time:
            self.pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0)
            time.sleep(0.05)

        self.stop()

    def move_left(self):
        # Positive z = anticlockwise, i.e. turn left on the spot.
        msg = Twist()
        msg.angular.z = self.turn_speed
        self.pub.publish(msg)

    def move_right(self):
        msg = Twist()
        msg.angular.z = -self.turn_speed
        self.pub.publish(msg)

    def move(self, linear_x, angular_z):
        """General version: any forward speed and any turn rate together."""
        msg = Twist()
        msg.linear.x = linear_x
        msg.angular.z = angular_z
        self.pub.publish(msg)
