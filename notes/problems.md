# Tuning Notes

None of the numbers in this robot came out of a textbook. Each one was a guess first, then a test run, then a correction. I'm keeping this log so that six months from now I can remember why a number is what it is, and not quietly undo something I already learned.

## 1. The camera feed comes first

At first the web page stayed black until the arm had finished moving, so for the first ten seconds of every run I had no idea what the robot could see. Now it grabs a camera frame before anything else, and the live view is up from the start.

## 2. More poses to come

The eight outside poses and six close-up poses cover the door I've been testing on. I'll add more poses as I learn which parts of a door go wrong most often.

## 3. Where the camera stops steering

I started with `CAMERA_STOP_DISTANCE = 2.7`. Any closer than that and the door fills the frame, so the box stops telling you anything about direction. The code now uses **2.8 m**, which gives a little more margin before handing over to the LiDAR.

## 4–6. How fast to crawl on LiDAR alone

I dropped `LIDAR_ONLY_SPEED` to **0.2 m/s** to be careful, but the approach became painfully slow and gained nothing in accuracy, so I put it back to **0.3 m/s**. Sometimes the cautious setting is just the slow one.

## 5. How long to look at each pose

On the outside sweep, the camera now scans for **1 second** per pose:

```python
scan_with_camera(
    detector,
    door_label,
    pose_name,
    1,
    csv_writer,
    saved_labels,
    file
)
```

The frame-level defects are large and the model sees them quickly. The close-up bolt poses still get 3 seconds, because bolts are small and the model needs a few frames to be confident.

## 7. One script to start everything

I got tired of opening three terminals and typing the same launch commands in the same order every time, so I added `run.bash`. It starts the UR driver and the LiDAR, then runs the inspection.

## 8. How close is close enough

For the bolt poses the base has to be right up against the door. The robot now creeps forward until the LiDAR reads **0.20 m**, then stops twice with a short pause in between:

```python
if front <= 0.20:
    panther.stop()
    time.sleep(0.5)
    panther.stop()
    print("Stopped at 0.20 m.")
    break
```

The second stop is there because one stop message sometimes got lost and the base kept rolling. It's a small line of code, but it came from watching the robot drift towards a door.

## 9. The Friday fixes: what happens when things go wrong

Until now, every note here was about the run going right. For version 7 I asked a different question: what does the robot do when the run goes wrong? I tested it against a simulated robot. When there was no door, it searched, gave up and then backed up blind. When the LiDAR lost the door at close range, it drove into it.

So the robot now stops when the LiDAR goes blind while driving towards a door, the final creep has a **12 s** time limit, it only reverses if it **reached a door**, and it never reverses after Ctrl+C. Big arm moves are capped at **60°/s**, and the door itself no longer appears in the defect report. None of the tuned numbers above changed. All these fixes are about the cases I hadn't tested yet.

