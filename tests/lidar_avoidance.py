"""
Early test: drive forward and steer away from walls using only the LiDAR.

No camera, no door - this is what we used to check the LiDAR sectors and
the Panther commands before main.py existed. Still handy for testing
the base on its own.

    python3 tests/lidar_avoidance.py
"""

# This lives in tests/, but it imports from controllers/ and positions/,
# so put the project root on the import path. That way
# "python3 tests/<file>.py" works from anywhere.
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import rclpy
import time

from controllers.lidar_controller import LidarController
from controllers.arm_controller import ArmController
from positions.arm_poses import (
    initial_pose,
    armed_pose,
)
from controllers.panther_controller import PantherController

# armed_look_bottom_pose and armed_look_top_pose used to be imported here,
# but they were removed from arm_poses.py, so the import crashed the script
# before it could run. The arm moves below are commented out anyway.


def main():
    rclpy.init()

    arm = ArmController()
    lidar = LidarController()
    panther = PantherController()

    FRONT_STOP_DISTANCE = 1.2   # stop if anything is closer than this ahead
    SIDE_SAFE_DISTANCE = 0.7    # turn away from walls closer than this

    try:
        # Arm test sequence - uncomment to move the arm before driving.
        # arm.move_arm(initial_pose)
        # time.sleep(5)

        # arm.move_arm(armed_pose)
        # time.sleep(5)

        while rclpy.ok():

            # spin_once also acts as our loop timer (up to 0.1 s per pass).
            rclpy.spin_once(lidar, timeout_sec=0.1)

            distances = lidar.get_distances()

            front = distances["front"]
            left = distances["left"]
            right = distances["right"]

            if front < FRONT_STOP_DISTANCE:
                panther.stop()
                continue

            # Wall on the left -> turn right, and the other way round.
            if left < SIDE_SAFE_DISTANCE:
                panther.move_right()

            elif right < SIDE_SAFE_DISTANCE:
                panther.move_left()

            else:
                panther.move_forward()

    except KeyboardInterrupt:
        pass

    finally:
        panther.stop()
        arm.destroy_node()
        lidar.destroy_node()
        panther.destroy_node()

        rclpy.shutdown()


if __name__ == "__main__":
    main()
