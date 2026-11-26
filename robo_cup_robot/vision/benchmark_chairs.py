"""Compare chair detection of several YOLO models on live RealSense frames.

Counts chairs that pass the receptionist seat filter (confidence >= 0.60 and
depth <= 4.5 m), their mean confidence, smaller far-away chairs seen, people,
and inference time. Saves one annotated image per model for the first frame.

    python -m robo_cup_robot.vision.benchmark_chairs
"""

import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
import torch
from sensor_msgs.msg import Image
from ultralytics import YOLO

from robo_cup_robot.vision.image_utils import image_msg_to_numpy
from robo_cup_robot.vision.receptionist_vision_node import ReceptionistVisionNode

ROOT = Path(__file__).resolve().parents[2]
CANDIDATES = Path(__file__).resolve().parent / "models" / "yolo11_candidates"
OUT = ROOT / "seat_test_results" / "chair_benchmark"
CONFIGS = [
    ("yolov8n CPU (old)", ROOT / "yolov8n.pt", "cpu", 640),
    ("yolov8n GPU", ROOT / "yolov8n.pt", 0, 640),
    ("yolo11s GPU", CANDIDATES / "yolo11s.pt", 0, 640),
    ("yolo11s GPU 960", CANDIDATES / "yolo11s.pt", 0, 960),
    ("yolo11m GPU", CANDIDATES / "yolo11m.pt", 0, 640),
    ("yolo11m GPU 960", CANDIDATES / "yolo11m.pt", 0, 960),
]


def grab_frames(count=15, timeout=10.0):
    rclpy.init()
    node = rclpy.create_node("chair_benchmark")
    frames, last = [], {}
    node.create_subscription(Image, "/camera/camera/color/image_raw",
                             lambda m: last.__setitem__("c", m), 5)

    def on_depth(message):
        if "c" in last and len(frames) < count:
            frames.append((image_msg_to_numpy(last["c"], "bgr8"),
                           image_msg_to_numpy(message, "16UC1")))

    node.create_subscription(Image, "/camera/camera/aligned_depth_to_color/image_raw", on_depth, 5)
    end = time.time() + timeout
    while len(frames) < count and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
    return frames


def main():
    frames = grab_frames()
    if not frames:
        raise SystemExit("No camera frames; is the RealSense driver running?")
    OUT.mkdir(parents=True, exist_ok=True)
    distance = ReceptionistVisionNode.calculate_accurate_distance
    print(f"{len(frames)} live frames\n")
    for name, weights, device, size in CONFIGS:
        if device != "cpu" and not torch.cuda.is_available():
            continue
        model = YOLO(str(weights))
        model.predict(frames[0][0], device=device, imgsz=size, verbose=False)  # warm up
        kept, confs, far, people, times = [], [], [], [], []
        for index, (frame, depth) in enumerate(frames):
            started = time.perf_counter()
            result = model.predict(frame, classes=[0, 56], conf=0.45, device=device,
                                   imgsz=size, verbose=False)[0]
            if device != "cpu":
                torch.cuda.synchronize()
            times.append((time.perf_counter() - started) * 1000)
            count, view = 0, frame.copy() if index == 0 else None
            people.append(sum(1 for c in result.boxes.cls.tolist() if int(c) == 0))
            for box, conf, cls in zip(result.boxes.xyxy.tolist(), result.boxes.conf.tolist(),
                                      result.boxes.cls.tolist()):
                if int(cls) != 56:
                    continue
                x1, y1, x2, y2 = map(int, box)
                metres = distance(None, depth, x1, y1, x2, y2)
                ok = conf >= 0.60 and 0 < metres <= 4.5
                if ok:
                    count += 1
                    confs.append(conf)
                elif metres == 0:
                    far.append(conf)
                if view is not None:
                    color = (0, 200, 0) if ok else (160, 160, 160)
                    cv2.rectangle(view, (x1, y1), (x2, y2), color, 2)
                    cv2.putText(view, f"{conf:.2f} {metres:.1f}m", (x1, max(12, y1 - 4)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)
            kept.append(count)
            if view is not None:
                cv2.imwrite(str(OUT / f"{name.replace(' ', '_')}.jpg"), view)
        print(f"{name:18s} usable chairs/frame {np.mean(kept):.1f} (min {min(kept)}, max {max(kept)})"
              f"  mean conf {np.mean(confs) if confs else 0:.2f}"
              f"  far chairs {len(far) / len(frames):.1f}/frame"
              f"  people {np.mean(people):.1f}  {np.mean(times):5.1f} ms")
    print(f"\nAnnotated images: {OUT}")


if __name__ == "__main__":
    main()
