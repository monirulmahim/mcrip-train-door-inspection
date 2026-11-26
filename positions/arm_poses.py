"""
Every arm pose the inspection uses.

All of these were taught by hand on the UR teach pendant and copied over in
degrees, because that's what the pendant shows. rad() converts them to the
radians the controller wants.

Joint order: base, shoulder, elbow, wrist 1, wrist 2, wrist 3.
If the robot is moved to a different spot relative to the door,
these will need re-teaching.
"""

import math


def rad(degrees):
    return [math.radians(degree) for degree in degrees]


# --- Driving poses ---
# initial_pose: where the arm is parked at the start.
# armed_pose: tucked in with the camera facing forward - used whenever the
# base is driving, so the camera can see the door and the arm stays in.
initial_pose = rad([210.40, -91.71, -148.71, -8.097, 89.11, 89.81])
armed_pose = rad([210.40, -49.17, -124.53, -9.06, 88.88, 89.81])

# --- Outside sweep (base at ~1.3 m from the door) ---
# Goes round the door frame: top first, then the bottom corners.
top_looking = rad([210.31, -67.93, -79.32, -4.46, 89.00, 89.81])
top_corner_right = rad([193.71, -93.14, -56.06, -13.08, 88.99, 89.81])
top_corner_middle = rad([193.68, -98.54, -67.12, -17.23, 88.85, 89.82])
bottom_corner_right = rad([197.20, -111.39, -82.16, -17.21, 88.81, 89.82])
bottom_bottom = rad([208.78, -110.69, -86.16, -16.81, 88.81, 89.82])
bottom_corner_left = rad([222.19, -108.90, -85.95, -16.82, 88.81, 89.81])
bottom_corner_middle = rad([222.08, -95.91, -80.94, -16.81, 88.80, 89.81])
bottom_top = rad([222.09, -89.80, -55.33, -16.78, 88.81, 89.81])


# --- Close-up sweep (base at ~0.20 m from the door) ---
# Two angles on each spot, so if one view is blocked or glary the other
# usually still gets it.

# Bolts on the right-hand middle of the door
inside_bolt_right_middle_one = rad([204.50, -151.78, -42.85, 11.84, 0.07, 87.42])
inside_bolt_right_middle_two = rad([207.14, -158.33, -39.35, 19.46, -16.14, 87.39])

# Where the missing bolt is on the right
inside_bolt_missing_right_one = rad([202.67, -145.77, -44.42, -0.92, -18.98, 98.53])
inside_bolt_missing_right_two = rad([197.68, -145.63, -44.23, -0.83, -12.61, 98.67])

# Rust patch, bottom left side.
# Getting here from the bolt poses swings wrist 2 by about 184 deg, so the
# arm controller stretches that move to about 3 s instead of 1.4 s.
rust_left_bottom_side_one = rad([220.60, -160.92, -73.49, -58.15, 171.38, -20.29])
rust_left_bottom_side_two = rad([219.33, -156.25, -73.52, -62.96, 161.48, -20.66])
