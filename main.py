"""
IRR - train door inspection run.

This is the script that actually drives a full inspection:
  1. look for an open door with the camera (rotate on the spot if it isn't in view)
  2. drive towards it with the camera keeping it centred
  3. switch to LiDAR only for the last stretch, because up close the door
     fills the whole frame and YOLO stops being useful for steering
  4. stop, sweep the arm through the inspection poses and log any defects
     to results.csv
  5. back away when we're done (or if anything goes wrong)

Run it from the project root (run.bash does this for you) so the relative
model path and the controllers/ imports resolve.
"""

import rclpy
import time
import threading
import csv
from datetime import datetime

from web.web_ser import start_web_server, update_camera_data

from controllers.lidar_controller import LidarController
from controllers.arm_controller import ArmController
from controllers.panther_controller import PantherController
from controllers.yolo_door_detector import DoorDetector

from positions.arm_poses import (
    initial_pose,
    armed_pose,
    top_looking,
    top_corner_right,
    top_corner_middle,
    bottom_corner_right,
    bottom_bottom,
    bottom_corner_left,
    bottom_corner_middle,
    bottom_top,
    inside_bolt_right_middle_one,
    inside_bolt_right_middle_two,
    inside_bolt_missing_right_one,
    inside_bolt_missing_right_two,
    rust_left_bottom_side_one,
    rust_left_bottom_side_two
)


CSV_FILE = "results.csv"

# Anything below this doesn't go in the report. It's deliberately stricter than
# the 0.25 the detector runs at, so the live view shows "maybe" boxes but the
# CSV only gets the ones we actually trust.
CONFIDENCE_LIMIT = 0.75

# These are what we drive to, not defects, so they never go in the report.
NOT_A_PROBLEM = {"door_open", "door_closed"}

# The final creep to 0.20 m should take about 5-6 s. If it takes longer than
# this, something is wrong (LiDAR stalled, wheels slipping), so stop anyway.
CREEP_TIMEOUT = 12.0


def save_detection_to_csv(
    csv_writer,
    saved_labels,
    door_label,
    pose_name,
    detection,
    file
):
    """Write one detection to the CSV if it's confident enough and new."""

    if detection is None:
        return

    confidence = detection["confidence"]

    if confidence < CONFIDENCE_LIMIT:
        return

    label = detection["label"]

    # The camera sees the door itself in almost every pose - that's not a defect.
    if label in NOT_A_PROBLEM:
        return

    # Each problem type is only logged once per inspection, otherwise the
    # same rust patch ends up in the file thirty times from one pose.
    # Downside: two different missing bolts only produce one row.
    if label in saved_labels:
        return

    saved_labels.add(label)

    x1, y1, x2, y2 = detection["bbox"]

    csv_writer.writerow([
        datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        door_label,
        label,
        pose_name,
        round(confidence, 2),
        detection["center_x"],
        detection["center_y"],
        x1,
        y1,
        x2,
        y2
    ])

    # Flush straight away so we don't lose rows if the run gets killed
    # halfway through an inspection.
    file.flush()

    print(f"Saved problem: {label} | confidence: {confidence:.2f}")


def scan_with_camera(
    detector,
    door_label,
    pose_name,
    duration,
    csv_writer,
    saved_labels,
    file
):
    """Keep running YOLO for `duration` seconds while the arm holds a pose."""

    print(f"Scanning camera during pose: {pose_name}")

    start_time = time.time()

    while time.time() - start_time < duration:

        # return_all=True because at this point we care about every defect
        # in the frame, not just the most confident box.
        detections, frame = detector.detect(
            return_frame=True,
            allowed_labels=None,
            return_all=True
        )

        # Push the annotated frame to the web page so we can watch live.
        update_camera_data(frame, detections)

        if detections:
            for detection in detections:
                save_detection_to_csv(
                    csv_writer=csv_writer,
                    saved_labels=saved_labels,
                    door_label=door_label,
                    pose_name=pose_name,
                    detection=detection,
                    file=file
                )

        time.sleep(0.1)


def move_until_022m(panther, lidar):
    """Creep forward until the LiDAR says we're 0.20 m from the door.

    The bolt poses only reach if the base is right up against the door,
    so this closes the last gap after the outside sweep.
    (Name says 0.22 from an earlier version - the stop point is 0.20 m.)
    """
    print("Moving robot at 0.22 m/s until 0.20 m...")

    start_time = time.time()

    while rclpy.ok():
        rclpy.spin_once(lidar, timeout_sec=0.1)
        front = lidar.get_distances()["front"]

        print(f"Front distance: {front:.2f} m")

        # We're driving at a door, so "nothing in front" can't be right.
        # It means the door is closer than the LiDAR can measure, or the
        # scan has dropped out. Either way the safe answer is to stop.
        if front == float('inf'):
            panther.stop()
            time.sleep(0.5)
            panther.stop()
            print("LiDAR lost the door up close. Stopped to be safe.")
            break

        if time.time() - start_time > CREEP_TIMEOUT:
            panther.stop()
            time.sleep(0.5)
            panther.stop()
            print(f"Creep took longer than {CREEP_TIMEOUT:.0f} s. Stopped to be safe.")
            break

        if front <= 0.20:
            # Stop twice with a pause in between - one stop message
            # occasionally got lost and the base kept rolling.
            panther.stop()
            time.sleep(0.5)
            panther.stop()
            print("Stopped at 0.20 m.")
            break

        panther.move(0.22, 0.0)
        time.sleep(0.05)


def inspect_door(arm, detector, door_label, panther, lidar):
    """Full door inspection: outside sweep, move in, then bolts and rust."""

    print(f"Starting inspection for: {door_label}")

    # First sweep - done from 1.3 m away, looking at the door frame and seal.
    inspection_poses = [
        ("top_looking", top_looking),
        ("top_corner_right", top_corner_right),
        ("top_corner_middle", top_corner_middle),
        ("bottom_corner_right", bottom_corner_right),
        ("bottom_bottom", bottom_bottom),
        ("bottom_corner_left", bottom_corner_left),
        ("bottom_corner_middle", bottom_corner_middle),
        ("bottom_top", bottom_top),
    ]

    # Second sweep - done right up against the door. These were taught
    # by hand on the pendant to look at specific bolts and a known rust spot.
    bolt_poses = [
        ("inside_bolt_right_middle_one", inside_bolt_right_middle_one),
        ("inside_bolt_right_middle_two", inside_bolt_right_middle_two),
        ("inside_bolt_missing_right_one", inside_bolt_missing_right_one),
        ("inside_bolt_missing_right_two", inside_bolt_missing_right_two),
        ("rust_left_bottom_side_one", rust_left_bottom_side_one),
        ("rust_left_bottom_side_two", rust_left_bottom_side_two)
    ]

    # Shared between both sweeps so a problem seen in the first sweep
    # isn't logged again in the second.
    saved_labels = set()

    # "w" means every run starts a fresh results.csv - copy it out first
    # if you want to keep the previous one.
    with open(CSV_FILE, mode="w", newline="") as file:
        csv_writer = csv.writer(file)

        csv_writer.writerow([
            "time",
            "problem_door_side",
            "problem_detection",
            "pose",
            "confidence",
            "center_x",
            "center_y",
            "bbox_x1",
            "bbox_y1",
            "bbox_x2",
            "bbox_y2"
        ])

        for pose_name, pose in inspection_poses:
            print(f"Moving arm to pose: {pose_name}")

            # Wait for the whole move, so the scan starts with the arm still
            # and the detection is logged against the right pose.
            time.sleep(arm.move_arm(pose))

            scan_with_camera(
                detector,
                door_label,
                pose_name,
                1,
                csv_writer,
                saved_labels,
                file
            )

        print("Bottom/top inspection complete.")

        # Tuck the arm in before the base moves again.
        print("Moving arm to armed pose before moving robot...")
        time.sleep(max(3, arm.move_arm(armed_pose)))

        move_until_022m(panther, lidar)

        for pose_name, pose in bolt_poses:
            print(f"Moving arm to bolt pose: {pose_name}")
            time.sleep(arm.move_arm(pose))

            # Longer scan here (3 s) - bolts are small and the model needs
            # a few frames to be confident about them.
            scan_with_camera(
                detector,
                door_label,
                pose_name,
                3,
                csv_writer,
                saved_labels,
                file
            )

        print("Returning arm to armed pose...")
        time.sleep(max(5, arm.move_arm(armed_pose)))

    print(f"Inspection CSV saved: {CSV_FILE}")


def rotate_search_for_door(
    detector,
    lidar,
    panther,
    turn_speed,
    obstacle_distance,
    door_confidence,
    max_search_time=20
):
    """Spin on the spot until the camera sees a door, or give up.

    Returns the detection if a door was found, otherwise None
    (timed out, or something got too close while turning).
    """

    print("Door not in front. Rotating to search for door...")

    start_time = time.time()

    while rclpy.ok() and time.time() - start_time < max_search_time:

        # Pull in the latest scan before reading distances.
        rclpy.spin_once(lidar, timeout_sec=0.1)

        distances = lidar.get_distances()

        front = distances["front"]
        left = distances["left"]
        right = distances["right"]

        # NOTE: none of the trained models (v1-v3) has a "door_closed"
        # class yet, so in practice only open doors are found here.
        # It's left in so a future model with that class just works.
        detection, frame = detector.detect(
            return_frame=True,
            allowed_labels=["door_open", "door_closed"]
        )

        update_camera_data(frame, detection)

        if detection is not None and detection["confidence"] >= door_confidence:

            panther.stop()
            time.sleep(0.3)
            panther.stop()

            print("Door found during rotation.")
            return detection

        # Turning on the spot can still clip something if we're
        # parked next to a wall, so bail out if anything is close.
        if (
            front < obstacle_distance or
            left < obstacle_distance or
            right < obstacle_distance
        ):

            panther.stop()
            print(f"Obstacle within {obstacle_distance:.2f} m. Stopping search.")
            return None

        panther.move(0.0, turn_speed)
        time.sleep(0.05)

    panther.stop()
    print("Door not found after search.")
    return None


def main():

    rclpy.init()

    arm = ArmController()
    lidar = LidarController()
    panther = PantherController()
    detector = DoorDetector("models/v3.pt")

    # Web view runs in the background (http://<robot-ip>:5000).
    # daemon=True so it dies with the main script.
    web_thread = threading.Thread(target=start_web_server, daemon=True)
    web_thread.start()

    # --- Distances (metres, as measured by the LiDAR) ---
    CAMERA_STOP_DISTANCE = 2.8    # stop using the camera to steer here
    FINAL_DOOR_DISTANCE = 1.3     # where the first inspection sweep happens
    FINAL_STOP_BUFFER = 0.08      # stop slightly early to allow for braking

    SIDE_SAFE_DISTANCE = 0.4      # nudge away from walls closer than this
    SEARCH_OBSTACLE_DISTANCE = 0.70

    # --- Detection ---
    DOOR_CONFIDENCE = 0.65
    DOOR_LOST_TIMEOUT = 20.0      # give up if the door stays out of view this long
    CENTER_TOLERANCE_PIXELS = 60  # how far off-centre the door can be (640 px wide frame)

    # --- Speeds (m/s and rad/s) ---
    FORWARD_SPEED = 0.4
    LIDAR_ONLY_SPEED = 0.3
    TURN_SPEED = 0.4

    camera_mode = True
    final_door_label = None

    # Only reverse away at the end if we actually got up to a door.
    # Backing up blind after a failed search or a crash isn't safe.
    reached_door = False
    door_lost_since = None

    try:
        # Give the UR driver, LiDAR and camera time to come up properly.
        print("[INFO] Initializing System...")
        time.sleep(10)

        # Grab a frame straight away so the web page has something to show
        # while the arm is still moving (see notes/problems.md, item 1).
        detection, frame = detector.detect(
            return_frame=True,
            allowed_labels=["door_open"]
        )

        update_camera_data(frame, detection)

        print("Moving arm to initial pose...")
        arm.move_arm(initial_pose)
        time.sleep(5)

        print("Moving arm to armed pose...")
        arm.move_arm(armed_pose)
        time.sleep(5)

        # Look again now the camera is where it will be while driving.
        # The first frame was taken from wherever the arm happened to be.
        print("Checking if door is in front...")
        detection, frame = detector.detect(
            return_frame=True,
            allowed_labels=["door_open"]
        )

        update_camera_data(frame, detection)

        if detection is None or detection["confidence"] < DOOR_CONFIDENCE:

            detection = rotate_search_for_door(
                detector=detector,
                lidar=lidar,
                panther=panther,
                turn_speed=TURN_SPEED,
                obstacle_distance=SEARCH_OBSTACLE_DISTANCE,
                door_confidence=DOOR_CONFIDENCE,
                max_search_time=20
            )

            if detection is None:
                print("Door not found or obstacle too close.")
                panther.stop()
                return

        final_door_label = detection["label"]
        print(f"Door found: {final_door_label}")

        # Main approach loop. Two phases:
        #   camera_mode = True  -> steer with YOLO until CAMERA_STOP_DISTANCE
        #   camera_mode = False -> drive straight on LiDAR until FINAL_DOOR_DISTANCE
        while rclpy.ok():

            rclpy.spin_once(lidar, timeout_sec=0.1)

            distances = lidar.get_distances()

            front = distances["front"]
            left = distances["left"]
            right = distances["right"]

            if camera_mode:

                detection, frame = detector.detect(
                    return_frame=True,
                    allowed_labels=["door_open"]
                )

                update_camera_data(frame, detection)

                if detection is None or detection["confidence"] < DOOR_CONFIDENCE:

                    # Lost the door - turn slowly until it's back in view,
                    # but not forever.
                    if door_lost_since is None:
                        door_lost_since = time.time()

                    if time.time() - door_lost_since > DOOR_LOST_TIMEOUT:
                        panther.stop()
                        print(
                            f"Door out of view for {DOOR_LOST_TIMEOUT:.0f} s. "
                            f"Giving up."
                        )
                        return

                    print("Door lost. Rotating slowly to find it again.")

                    if (
                        front < SEARCH_OBSTACLE_DISTANCE or
                        left < SEARCH_OBSTACLE_DISTANCE or
                        right < SEARCH_OBSTACLE_DISTANCE
                    ):
                        print(
                            f"Obstacle within {SEARCH_OBSTACLE_DISTANCE:.2f} m. "
                            f"Stopping."
                        )
                        panther.stop()
                        continue

                    panther.move(0.0, TURN_SPEED)
                    continue

                door_lost_since = None

                door_label = detection["label"]
                error_x = detection["error_x"]
                final_door_label = door_label

                print(
                    f"Detected {door_label} | "
                    f"confidence: {detection['confidence']:.2f} | "
                    f"front: {front:.2f} m | "
                    f"error_x: {error_x:.1f}"
                )

                # Turn on the spot until the door is roughly in the middle
                # of the image. Positive error = door is right of centre.
                if abs(error_x) > CENTER_TOLERANCE_PIXELS:

                    if error_x > 0:
                        print("Door is on right. Turning right.")
                        panther.move(0.0, -TURN_SPEED)

                    else:
                        print("Door is on left. Turning left.")
                        panther.move(0.0, TURN_SPEED)

                    continue

                print("Door centered.")

                if front > CAMERA_STOP_DISTANCE:

                    print(
                        f"Moving with camera until {CAMERA_STOP_DISTANCE} m. "
                        f"Current distance: {front:.2f} m"
                    )

                    # Keep off the walls on the way in.
                    if left < SIDE_SAFE_DISTANCE:
                        print("Too close on left. Adjusting right.")
                        panther.move(0.0, -TURN_SPEED)

                    elif right < SIDE_SAFE_DISTANCE:
                        print("Too close on right. Adjusting left.")
                        panther.move(0.0, TURN_SPEED)

                    else:
                        panther.move(FORWARD_SPEED, 0.0)

                    continue

                # Close enough - hand over to the LiDAR for the rest.
                panther.stop()
                time.sleep(0.3)
                panther.stop()

                print(f"Reached {CAMERA_STOP_DISTANCE} m from door.")
                print("Ignoring camera/YOLO for movement.")
                print(f"Using LiDAR only until {FINAL_DOOR_DISTANCE} m.")

                camera_mode = False
                time.sleep(1)
                continue

            # ---- LiDAR-only phase ----
            print(
                f"LiDAR only mode | "
                f"front: {front:.2f} m | "
                f"left: {left:.2f} m | "
                f"right: {right:.2f} m"
            )

            # Between 2.8 m and 1.3 m the door is always in LiDAR range, so
            # "nothing in front" means the scan has dropped out. Don't drive blind.
            if front == float('inf'):
                panther.stop()
                print("No LiDAR reading in front. Waiting...")
                time.sleep(0.05)
                continue

            if front <= FINAL_DOOR_DISTANCE + FINAL_STOP_BUFFER:

                panther.stop()
                time.sleep(0.5)
                panther.stop()

                print(f"Reached final door distance: {front:.2f} m")
                print(f"Final door state: {final_door_label}")

                reached_door = True

                inspect_door(arm,
                             detector,
                             final_door_label,
                             panther,
                             lidar)

                print("Door inspection complete.")
                break

            if left < SIDE_SAFE_DISTANCE:
                print("Too close on left. Adjusting right.")
                panther.move(0.0, -TURN_SPEED)

            elif right < SIDE_SAFE_DISTANCE:
                print("Too close on right. Adjusting left.")
                panther.move(0.0, TURN_SPEED)

            else:
                print("Moving forward slowly using LiDAR only.")
                panther.move(LIDAR_ONLY_SPEED, 0.0)

            time.sleep(0.05)

    except KeyboardInterrupt:
        # Ctrl+C is usually "stop now", so don't start reversing after it.
        print("Keyboard interrupt received.")
        reached_door = False

    finally:
        print("Stopping robot...")

        panther.stop()

        # Reverse 2 m to get clear of the door - but only if we actually
        # drove up to one. The path behind us is the way we came in, so it
        # should be clear. After a failed search, a crash before the door,
        # or Ctrl+C, we just stop where we are.
        if reached_door:
            print("Backing away from the door...")
            panther.move_back(2)
            time.sleep(2)

        panther.stop()
        detector.stop()

        arm.destroy_node()
        lidar.destroy_node()
        panther.destroy_node()

        rclpy.shutdown()


if __name__ == "__main__":
    main()
