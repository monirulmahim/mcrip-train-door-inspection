"""
Turns the raw RPLidar scan into three numbers: how close is the nearest
thing in front, on the left and on the right.

Run this file on its own to sanity-check the sensor:
    python3 -m controllers.lidar_controller
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import math
import time


class LidarController(Node):

    def __init__(self):
        super().__init__('lidar_controller')

        # Start at "nothing seen" until the first scan arrives.
        self.front_distance = float('inf')
        self.left_distance = float('inf')
        self.right_distance = float('inf')

        # The LiDAR is mounted facing backwards on the Panther,
        # so every angle gets rotated by 180 degrees.
        self.rotation_offset = math.pi

        self.sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.callback,
            10
        )

        self.get_logger().info("LIDAR CONTROLLER STARTED")

    def clean(self, r):
        """Drop readings we can't trust.

        Anything under 0.15 m is usually the robot seeing its own frame
        (or the arm) rather than a real obstacle.
        """
        return (
            not math.isnan(r)
            and not math.isinf(r)
            and r > 0.15
        )

    def callback(self, msg):
        front_vals = []
        left_vals = []
        right_vals = []

        for i, r in enumerate(msg.ranges):

            # Work out which direction this reading points in.
            angle = msg.angle_min + i * msg.angle_increment + self.rotation_offset

            # Wrap back into -pi..pi after adding the offset.
            angle = math.atan2(math.sin(angle), math.cos(angle))

            if not self.clean(r):
                continue

            # Front: roughly +/- 17 degrees
            if -0.3 <= angle <= 0.3:
                front_vals.append(r)

            # Left: about 46 to 92 degrees
            elif 0.8 <= angle <= 1.6:
                left_vals.append(r)

            # Right: the mirror of left
            elif -1.6 <= angle <= -0.8:
                right_vals.append(r)

        # Closest point wins - we care about the nearest thing, not the average.
        # If a sector has no good readings it comes back as inf ("clear"),
        # which also happens when something is closer than 0.15 m.
        self.front_distance = min(front_vals) if front_vals else float('inf')
        self.left_distance = min(left_vals) if left_vals else float('inf')
        self.right_distance = min(right_vals) if right_vals else float('inf')

    def get_distances(self):
        """Latest distances in metres. Call rclpy.spin_once() first to refresh."""
        return {
            "front": self.front_distance,
            "left": self.left_distance,
            "right": self.right_distance
        }


def main():
    # Standalone test: print the three distances once a second.
    rclpy.init()

    lidar = LidarController()

    try:
        while rclpy.ok():
            rclpy.spin_once(lidar, timeout_sec=0.1)

            distances = lidar.get_distances()

            print("\nLIDAR: ")
            print(f"Front: {distances['front']:.2f}")
            print(f"Left : {distances['left']:.2f}")
            print(f"Right: {distances['right']:.2f}")
            print('')
            time.sleep(1)

    except KeyboardInterrupt:
        pass

    lidar.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
