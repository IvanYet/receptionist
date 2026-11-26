"""Test the receptionist drink search (best.pt) live.

Two sources:
  --camera realsense   read the RealSense driver that is already running
  --camera /dev/video6 a USB webcam, published on the RealSense colour topic

Either way the unchanged ``find_favorite_drink`` from drink_finder.py runs the
search exactly as in the task.

Keys in the preview window:
  c = search for coffee, g = green tea, w = mineral water, q = quit
"""

import argparse
import threading

import cv2
import rclpy
from sensor_msgs.msg import Image
from ultralytics import YOLO

from robo_cup_robot.vision.drink_finder import (
    DRINK_CLASSES, IMAGE_TOPIC, WEIGHTS, _normalize_label, find_favorite_drink,
)
from robo_cup_robot.vision.image_utils import image_msg_to_numpy

KEYS = {ord("c"): "coffee", ord("g"): "green tea", ord("w"): "mineral water"}


def search(drink):
    print(f"\n[SEARCH] Looking for {drink!r} (up to 30 s)...", flush=True)
    found, observed, position = find_favorite_drink(drink)
    print(f"[RESULT] found={found} position={position} observed={observed}", flush=True)


def publish_frame(node, publisher, frame):
    msg = Image()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.header.frame_id = "webcam"
    msg.height, msg.width = frame.shape[:2]
    msg.encoding = "bgr8"
    msg.step = msg.width * 3
    msg.data = frame.tobytes()
    publisher.publish(msg)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--camera", default="/dev/video6",
                        help="webcam device or index, or 'realsense' for the running RealSense")
    args = parser.parse_args()
    use_realsense = args.camera == "realsense"

    rclpy.init()
    node = rclpy.create_node("drink_test_viewer")
    latest, cap, publisher = {}, None, None
    if use_realsense:
        # Only read the RealSense topic; publish nothing.
        node.create_subscription(
            Image, IMAGE_TOPIC, lambda m: latest.__setitem__("frame", image_msg_to_numpy(m, "bgr8")), 2)
        threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    else:
        camera = int(args.camera) if args.camera.isdigit() else args.camera
        cap = cv2.VideoCapture(camera, cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        if not cap.isOpened():
            raise SystemExit(f"Could not open webcam {args.camera}")
        publisher = node.create_publisher(Image, IMAGE_TOPIC, 10)

    preview_model = YOLO(WEIGHTS)
    drink_ids = [i for i, name in preview_model.names.items()
                 if _normalize_label(name) in DRINK_CLASSES]
    print(f"Source: {'RealSense' if use_realsense else args.camera}")
    print(f"Showing only: {[preview_model.names[i] for i in drink_ids]}")
    print("Keys: c=coffee  g=green tea  w=mineral water  q=quit", flush=True)
    worker = None

    try:
        while True:
            if use_realsense:
                frame = latest.get("frame")
                if frame is None:
                    cv2.waitKey(30)
                    continue
                frame = frame.copy()
            else:
                ok, frame = cap.read()
                if not ok:
                    print("Webcam frame grab failed")
                    break
                publish_frame(node, publisher, frame)

            plotted = preview_model.predict(frame, device="cpu", verbose=False, classes=drink_ids)[0].plot()
            width = frame.shape[1]
            for x in (width // 3, 2 * width // 3):
                cv2.line(plotted, (x, 0), (x, frame.shape[0]), (200, 200, 200), 1)
            busy = worker is not None and worker.is_alive()
            cv2.putText(plotted, "SEARCHING..." if busy else "c / g / w to search, q to quit",
                        (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            cv2.imshow("best.pt drinks", plotted)

            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            if key in KEYS and not busy:
                worker = threading.Thread(target=search, args=(KEYS[key],), daemon=True)
                worker.start()
    finally:
        if cap is not None:
            cap.release()
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
