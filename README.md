# MCRIP: Mobile Collaborative Robotic Inspection Platform

> **A note before you start:** I uploaded this several months after the draft testing, so the code may not match the robot setup exactly as it was then. If you find any issues, please try to fix them, and if you can, let me know what you changed so the next person doesn't run into the same problem.

I had the opportunity to work on MCRIP with the **Institute of Railway Research (IRR) at the University of Huddersfield**. My job was to connect everything into one system: the mobile platform, the robot arm, the LiDAR, the camera and the intelligent brain that decides what to do next.

At 14:42:57 on 13 July 2026, my robot wrote one line into a spreadsheet: `missing_bolt, 0.78`. Nobody was at the keyboard. It had found the train door, driven up to it, looked closely at the bolts and noticed one wasn't there. This repository is how that line got there.

## What it does

MCRIP uses a **Husarion Panther** base, a **UR5e** arm, an **RPLidar** and an **Intel RealSense** camera running a YOLO model I trained to find door defects.

1. Find an open door with the camera, rotating on the spot if it isn't in view.
2. Drive towards it with the camera keeping it centred, then switch to the LiDAR at 2.8 m.
3. Stop at 1.3 m and sweep the arm around the door frame.
4. Creep in to 0.20 m and inspect the bolts and a rust patch close up.
5. Write every defect with at least 0.75 confidence to `results.csv`, then back away.

Watch it live at `http://<robot-ip>:5000`.

## What needs to be installed on the robot

**On the robot's computer:**

- **ROS 2**, the same distro your Panther and UR drivers support
- **Husarion Panther ROS 2 driver**, which usually comes preinstalled on the Panther and must be running
- **UR driver** and **RPLidar driver**:
  ```bash
  sudo apt install ros-$ROS_DISTRO-ur ros-$ROS_DISTRO-rplidar-ros
  ```
- **Python packages** (Ultralytics, RealSense, OpenCV, Flask, OpenVINO):
  ```bash
  pip install -r requirements.txt
  ```
- **LiDAR access:** add your user to the `dialout` group so the RPLidar's USB port can be opened:
  ```bash
  sudo usermod -aG dialout $USER
  ```
- **Optional:** `x11vnc` (`sudo apt install x11vnc`) to see the robot's desktop remotely

**On the UR5e teach pendant:**

- Install the **External Control URCap** and set it to point at the robot's computer.
- Keep the arm reachable at `10.15.20.50`, or change the IP in `run.bash`.
- Put the pendant in **remote control** and play the External Control program before each run.

**Hardware:** plug the RealSense camera into a **USB 3** port, because USB 2 can't keep up with the colour stream.

## Running it

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
./run.bash
```

`models/v3.pt` detects: door_open, door_seal_damaged, loose Bolt, missing_bolt, paint_scratch, probably_rust.

## Project layout

```
main.py              the full inspection run
run.bash             starts the UR driver and LiDAR, then main.py
controllers/         arm, LiDAR, base and camera/YOLO
positions/           arm poses, taught by hand on the pendant
web/                 live camera page
models/              YOLO weights (v1-v3)
tests/               standalone arm, base and LiDAR tests
notes/problems.md    tuning notes
```
