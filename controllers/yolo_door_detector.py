"""
RealSense camera + YOLO in one class.

Each call to detect() grabs a fresh colour frame, runs the model on it and
draws the boxes onto the frame so the web page can show what the robot sees.

Classes in models/v3.pt:
    door_open, door_seal_damaged, loose Bolt, missing_bolt,
    paint_scratch, probably_rust
(v2 is the same without probably_rust; v1 also has no missing_bolt.)
"""

import pyrealsense2 as rs
import numpy as np
import cv2

from ultralytics import YOLO


class DoorDetector:

    def __init__(self, model_path="models/v2.pt"):

        self.model = YOLO(model_path)

        # Only the colour stream - we don't use depth (distance comes from
        # the LiDAR), so there's no point streaming it.
        self.pipeline = rs.pipeline()
        self.config = rs.config()

        self.config.enable_stream(
            rs.stream.color,
            640,
            480,
            rs.format.bgr8,   # BGR so OpenCV can use it directly
            30
        )

        self.pipeline.start(self.config)

    def detect(
        self,
        return_frame=False,
        allowed_labels=None,
        return_all=False
    ):
        """Run YOLO on the next camera frame.

        allowed_labels - only keep these classes (None = keep everything)
        return_all     - True: list of every detection
                         False: just the single most confident one (or None)
        return_frame   - also hand back the annotated image
        """

        # Blocks until the camera has a new frame (~33 ms at 30 fps).
        # Throws an error after 5 s if the camera has gone away.
        frames = self.pipeline.wait_for_frames()
        color_frame = frames.get_color_frame()

        # Keep the return shape the same even when there's no frame,
        # so callers can always unpack it the same way.
        if not color_frame:
            if return_all:
                return ([], None) if return_frame else []

            return (None, None) if return_frame else None

        frame = np.asanyarray(color_frame.get_data())

        height, width, _ = frame.shape

        # Low threshold on purpose - we'd rather see weak boxes on the live
        # view. The real cut-off happens in main.py.
        results = self.model(frame, verbose=False, conf=0.25)[0]

        detections = []

        best_detection = None
        best_confidence = 0.0

        for box in results.boxes:

            class_id = int(box.cls[0])
            confidence = float(box.conf[0])
            label = self.model.names[class_id]

            if allowed_labels is not None and label not in allowed_labels:
                continue

            x1, y1, x2, y2 = box.xyxy[0].tolist()

            center_x = (x1 + x2) / 2
            center_y = (y1 + y2) / 2

            detection = {
                "label": label,
                "confidence": confidence,

                "center_x": center_x,
                "center_y": center_y,

                "frame_center_x": width / 2,
                "frame_center_y": height / 2,

                # How far the box is from the middle of the image, in pixels.
                # This is what main.py steers with: negative = left, positive = right.
                "error_x": center_x - (width / 2),

                "bbox": [x1, y1, x2, y2]
            }

            detections.append(detection)

            if confidence > best_confidence:
                best_confidence = confidence
                best_detection = detection

            # Draw the box and label for the live view.
            cv2.rectangle(
                frame,
                (int(x1), int(y1)),
                (int(x2), int(y2)),
                (0, 255, 0),
                2
            )

            cv2.putText(
                frame,
                f"{label} {confidence:.2f}",
                (int(x1), int(y1) - 10),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 255, 0),
                2
            )

        if return_all:
            return (detections, frame) if return_frame else detections

        return (best_detection, frame) if return_frame else best_detection

    def stop(self):
        # Release the camera so the next run can open it.
        self.pipeline.stop()
