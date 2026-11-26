"""
Standalone base test - drive 1 m forward, wait, drive 1 m back.

This was the first version of the Panther controller, kept as a quick test.
main.py uses controllers/panther_controller.py, not this file.

    python3 tests/panther_scripts.py

Distances are timed (distance / speed), so expect it to be a bit off
on carpet or a slope. There's no obstacle checking - clear the path first.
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

        # Slower than the main controller - this was for first tests indoors.
        self.forward_speed = 0.2
        self.turn_speed = 0.3

    # =========================
    # BASIC MOTIONS
    # =========================

    def stop(self):

        msg = Twist()
        self.pub.publish(msg)

    def move_forward(self):

        msg = Twist()
        msg.linear.x = self.forward_speed
        self.pub.publish(msg)

    def move_backward(self):

        msg = Twist()
        msg.linear.x = -self.forward_speed
        self.pub.publish(msg)

    # =========================
    # DISTANCE CONTROL
    # =========================

    def go_distance(self, distance):
        """Drive forward roughly `distance` metres."""

        # 1 m at 0.2 m/s = 5 s of driving.
        duration = distance / self.forward_speed

        self.get_logger().info(
            f"Moving forward {distance} meters"
        )

        start_time = time.time()

        # Keep sending the command every 0.1 s, otherwise the driver times out.
        while time.time() - start_time < duration:

            self.move_forward()
            time.sleep(0.1)

        self.stop()

    def return_distance(self, distance):
        """Reverse the same way."""

        duration = distance / self.forward_speed

        self.get_logger().info(
            f"Returning back {distance} meters"
        )

        start_time = time.time()

        while time.time() - start_time < duration:

            self.move_backward()
            time.sleep(0.1)

        self.stop()


def main(args=None):

    rclpy.init(args=args)

    robot = PantherController()

    # Give the publisher a moment to connect to the driver.
    time.sleep(1)

    robot.go_distance(1.0)

    time.sleep(2)

    robot.return_distance(1.0)

    robot.stop()

    rclpy.shutdown()


if __name__ == '__main__':
    main()
