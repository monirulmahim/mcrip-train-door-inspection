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

## Running it

You need ROS 2 sourced, the Panther driver running, and the UR pendant in remote control.

```bash
pip install -r requirements.txt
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

## What's next

Right now MCRIP knows one door. Next I want it to face a door it has never seen and still work out where to look.
