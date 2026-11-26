"""
Small Flask server so we can watch the robot's camera from a laptop.

    http://<robot-ip>:5000            live view with boxes drawn on
    http://<robot-ip>:5000/detection  latest detections as JSON

main.py starts this in a background thread and pushes frames into it with
update_camera_data(). You can also run this file on its own to test the
camera and model without moving the robot.
"""

from flask import Flask, Response, jsonify
import cv2
import threading
import time

from controllers.yolo_door_detector import DoorDetector

app = Flask(__name__)

# Shared between the robot loop (writes) and Flask (reads),
# so everything goes through the lock.
latest_frame = None
latest_detection = []
frame_lock = threading.Lock()


def update_camera_data(frame, detection):
    """Called by the robot code every time it has a new frame."""
    global latest_frame, latest_detection

    with frame_lock:
        # Copy so the robot code can keep drawing on its own frame.
        latest_frame = frame.copy() if frame is not None else None
        latest_detection = detection if detection is not None else []


def generate_frames():
    """Endless stream of JPEGs for the <img> tag (MJPEG)."""
    global latest_frame

    while True:
        with frame_lock:
            frame = latest_frame.copy() if latest_frame is not None else None

        if frame is None:
            time.sleep(0.03)
            continue

        ret, buffer = cv2.imencode(
            ".jpg",
            frame,
            [cv2.IMWRITE_JPEG_QUALITY, 70]
        )

        if not ret:
            continue

        yield (
            b"--frame\r\n"
            b"Content-Type: image/jpeg\r\n\r\n" +
            buffer.tobytes() +
            b"\r\n"
        )

        # Cap at ~30 fps. Without this, each open browser tab re-encodes the
        # same frame as fast as the CPU allows and slows YOLO down.
        time.sleep(0.03)


@app.route("/")
def index():
    return """
    <html>
        <body style="background:black;color:white;">
            <h1>IRR</h1>
            <h2>Door Camera View</h2>

            <img src="/video_feed" width="640" height="480">

            <p>
                <a href="/detection" style="color:lime;">
                    Detection Data
                </a>
            </p>
        </body>
    </html>
    """


@app.route("/video_feed")
def video_feed():
    return Response(
        generate_frames(),
        mimetype="multipart/x-mixed-replace; boundary=frame"
    )


@app.route("/detection")
def detection():
    with frame_lock:
        data = latest_detection
    return jsonify(data)


def start_web_server():
    # 0.0.0.0 so it can be reached from other machines on the network.
    # No reloader - it would try to start a second copy inside the thread.
    app.run(
        host="0.0.0.0",
        port=5000,
        debug=False,
        use_reloader=False
    )


def camera_loop():
    """Standalone mode only: run the camera + model without the robot."""
    # Same model as main.py. This used to point at
    # models/best_openvino_model, which isn't in the project, so standalone
    # mode crashed on start. If you export an OpenVINO version later,
    # point this at that folder instead.
    detector = DoorDetector(
        model_path="models/v3.pt"
    )

    try:
        while True:
            detections, frame = detector.detect(
                return_frame=True,
                return_all=True
            )

            update_camera_data(frame, detections)

            if detections:
                print("Detected labels:")
                for det in detections:
                    print(
                        f"{det['label']} | "
                        f"Conf: {det['confidence']:.2f}"
                    )
            else:
                print("No object detected")

            time.sleep(0.03)

    finally:
        detector.stop()


def main():
    # Camera in the background, Flask in the foreground.
    camera_thread = threading.Thread(
        target=camera_loop,
        daemon=True
    )

    camera_thread.start()

    start_web_server()


if __name__ == "__main__":
    # Run from the project root: python3 -m web.web_ser
    main()
