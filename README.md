# IRR: A Robot That Inspects Train Doors

> **A note before you start:** I uploaded this several months after the draft testing, so the code may not match the robot setup exactly as it was then. If you find any issues, please try to fix them, and if you can, let me know what you changed so the next person doesn't run into the same problem.

At 14:42:57 on 13 July 2026, my robot wrote one line into a spreadsheet:

```
door_open, missing_bolt, inside_bolt_missing_right_one, 0.78
```

There was no one at the keyboard. The robot had found the door, driven up to it, swept its arm around the frame, moved in close and looked at the right-hand bolts. It saw a gap where a bolt should have been and wrote it down. It was one row in a CSV file, and I've never been prouder of a CSV file.

This repository is how that row got there.

## What I was trying to build

Train door inspection is slow, repetitive work. Someone walks along with a torch and looks at the same seals, bolts and corners on door after door. I wanted to see whether a robot could do one door properly: find it on its own, get into the right position and come back with a list of real problems. A video full of boxes wasn't enough.

The robot is three machines bolted together, and most of the work was getting them to cooperate:

- **Husarion Panther**, the wheeled base that gets us to the door
- **UR5e arm**, which carries the camera to wherever it needs to look
- **RPLidar**, which says how far away things are, plus an **Intel RealSense** camera running a YOLO model I trained for door defects

## How a run goes

I split the approach into stages, because each sensor is only good at part of the job.

1. **Find the door.** The camera looks for an open door. If it can't see one, the base turns slowly on the spot for up to 20 seconds and stops early if anything comes within 0.7 m.
2. **Drive in with the camera.** YOLO keeps the door centred in the image to within 60 pixels while the base drives at 0.4 m/s. If a wall gets within 0.4 m, the robot steers away from it.
3. **Switch to the LiDAR at 2.8 m.** Up close the door fills the whole frame, and a box that covers the entire image is no use for steering. From here the LiDAR does the work at 0.3 m/s.
4. **Stop at 1.3 m and sweep the frame.** The arm visits eight poses around the top and bottom corners, and the camera scans for one second at each.
5. **Move in to 0.20 m and look closely.** Six more poses, aimed at the bolts and a rust patch, each scanned for three seconds.
6. **Write the report and back away.** Any defect seen with at least 0.75 confidence goes into `results.csv`. Each type of problem is logged once, and the door itself is never logged as a problem. The robot only reverses if it actually reached a door.

You can watch all of this live at `http://<robot-ip>:5000`. That page is how I learned to trust what the robot was doing.

## What the model looks for

| Model | Classes |
|---|---|
| `v1.pt` | door_open, door_seal_damaged, loose Bolt, paint_scratch |
| `v2.pt` | v1 + missing_bolt |
| `v3.pt` | v2 + probably_rust (**used by `main.py`**) |

All three are fine-tuned from YOLO11s. None of them has a `door_closed` class yet. The search code still accepts that label, so a future model that includes it will work without code changes.

## Running it

You need ROS 2 sourced, the Panther driver running, and the UR pendant in remote control with the External Control program playing. Then:

```bash
pip install -r requirements.txt
./run.bash
```

`run.bash` starts the UR driver and the LiDAR, then runs `main.py`. To start them by hand (useful when one of them is misbehaving):

```bash
ros2 launch ur_robot_driver ur_control.launch.py \
  ur_type:=ur5e \
  robot_ip:=10.15.20.50 \
  launch_rviz:=false

ros2 run rplidar_ros rplidar_node
```

To see the robot's desktop from a laptop:

```bash
x11vnc -forever -shared -usepw -display :0
```

## Where things live

```
main.py                   the full inspection run
run.bash                  starts the drivers, then main.py
controllers/
  arm_controller.py       sends joint poses to the UR5e
  lidar_controller.py     front / left / right distances from the scan
  panther_controller.py   velocity commands for the base
  yolo_door_detector.py   RealSense + YOLO, draws boxes for the live view
positions/arm_poses.py    every arm pose, taught by hand on the pendant
web/web_ser.py            the live camera page
models/                   v1.pt, v2.pt, v3.pt
tests/
  arm_controller.py       sends the arm to armed_pose, nothing else
  panther_scripts.py      drives the base 1 m forward and back
  lidar_avoidance.py      early LiDAR-only driving test
config/robot_config.yaml  empty for now
notes/problems.md         my tuning notes
results.csv               the report from the last run
```

Each test runs on its own, for example `python3 tests/panther_scripts.py`.

## The Friday fixes

Version 7 worked whenever things went to plan. Before trusting it near a train, I ran it against a simulated robot to see what happened when they didn't. Four answers worried me, so I fixed them:

- **It reversed 2 m every time the script ended,** even after Ctrl+C, after a crash or when it never found a door. Now it only backs away after it has actually reached a door. Ctrl+C means stop, so after Ctrl+C it stops where it is.
- **Inside about 0.15 m the LiDAR went blind and the robot kept driving.** In the simulation it hit the door. Now a "nothing in front" reading while driving towards a door makes the robot stop, and the final creep also has a 12-second limit as a backstop.
- **Every arm move got 1.4 seconds, however far it went.** Small moves still get 1.4 s, but no joint now goes faster than 60°/s, so the 184° wrist swing to the rust poses takes about 3 s. The camera also waits for each move to finish, so every detection is logged against the pose it was really seen from.
- **The door itself was logged as a defect.** `door_open` now stays out of the report.

There were smaller fixes too. The door check now happens after the arm reaches its driving pose. A lost door no longer means spinning forever: the robot gives up after 20 seconds. `pip install -r requirements.txt` works now and lists everything the project needs. The test scripts run from any folder, and the arm test no longer swings the base round 210°.

## Where this goes next

Right now the robot knows one door, and its close-up poses were taught for that door's bolts. The next step is the one I care about most: a robot that can face a door it has never seen and still work out where to look. To get there I'll need poses that adapt to what the camera finds instead of following a fixed list, and a report that records every missing bolt rather than only the first. One row in a CSV showed me the idea works. Now I want to see it work on the second door.
