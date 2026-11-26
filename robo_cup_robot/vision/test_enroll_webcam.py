"""Live webcam test of the receptionist guest enrollment and recognition.

Runs the vision node's real enrollment step (``_step_enrollment``) and
``GuestIdentityManager`` with YOLO person tracking, OSNet and YuNet/SFace.
A webcam has no depth, so "nearest" uses person-box height as a stand-in
(taller box = closer); the robot uses RealSense depth instead.

Keys: e = enroll next guest (guest_1, guest_2, ...), r = reset all guests, q = quit
"""

import argparse
import time
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
from ultralytics import YOLO

from robo_cup_robot.vision.face_encoder import FaceEncoder
from robo_cup_robot.vision.guest_identity import GuestIdentityManager
from robo_cup_robot.vision.osnet_encoder import OsnetEncoder
from robo_cup_robot.vision.receptionist_vision_node import ReceptionistVisionNode

VISION = Path(__file__).resolve().parent
ENROLL_TIMEOUT = 33.0


def make_enroller():
    """A vision node without ROS: only the identity/enrollment state it needs."""
    node = ReceptionistVisionNode.__new__(ReceptionistVisionNode)
    node.identity_manager = GuestIdentityManager()
    node.identity_enrollment = None
    node.last_identity_by_track = {}
    node.face_encoder = FaceEncoder()
    node.messages = []
    node.publish_identity_status = lambda g, s, d="": node.messages.append(f"{g}: {s} {d}")
    node.get_logger = lambda: SimpleNamespace(info=lambda m: (print(m), node.messages.append(m)))
    # No depth on a webcam: a taller box means a closer person.
    node.calculate_accurate_distance = lambda depth, x1, y1, x2, y2: round(300.0 / max(1, y2 - y1), 2)
    return node


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--camera", default="/dev/video6")
    args = parser.parse_args()
    camera = int(args.camera) if args.camera.isdigit() else args.camera
    cap = cv2.VideoCapture(camera, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    if not cap.isOpened():
        raise SystemExit(f"Could not open webcam {args.camera}")

    detector = YOLO(str(VISION.parents[1] / "yolov8n.pt"))
    osnet = OsnetEncoder(VISION / "models" / "osnet_x0_25_msmt17.onnx")
    node = make_enroller()
    next_guest = 1
    last_encode = 0.0
    identity_by_track = {}
    faces = []
    print("Keys: e = enroll next guest, r = reset guests, q = quit")

    while True:
        ok, frame = cap.read()
        if not ok:
            break
        result = detector.track(frame, persist=True, tracker="botsort.yaml", classes=[0],
                                conf=0.45, device="cpu", verbose=False)[0]
        people = [(*map(int, b.xyxy[0]), int(b.id[0]) if b.id is not None else None)
                  for b in result.boxes]
        now = time.monotonic()

        if now - last_encode >= 0.45:
            last_encode = now
            embeddings = osnet.encode_batch([frame[max(0, y1):y2, max(0, x1):x2].copy()
                                             for x1, y1, x2, y2, _ in people])
            faces = node.face_encoder.faces_for_people(frame, [p[:4] for p in people])
            observations = [{"track_id": p[4], "embedding": embeddings[i], "face": faces[i]}
                            for i, p in enumerate(people) if p[4] is not None]
            identity_by_track = {item["track_id"]: item
                                 for item in node.identity_manager.observe(observations, now)}
            failed = node._step_enrollment(people, embeddings, faces, identity_by_track, np.zeros((1, 1)), now)
            enrollment = node.identity_enrollment
            if enrollment is not None and now - enrollment["started_at"] > enrollment["timeout"]:
                node.identity_enrollment = None
                failed = (enrollment["guest_id"], "timed out")
            if failed:
                node.messages.append(f"{failed[0]}: FAILED {failed[1]}")
                print(node.messages[-1])

        enrollment = node.identity_enrollment
        for index, (x1, y1, x2, y2, track_id) in enumerate(people):
            info = identity_by_track.get(track_id, {})
            locked = enrollment is not None and enrollment["track_id"] == track_id
            color = (0, 165, 255) if locked else (0, 200, 0) if info.get("guest_id") else (200, 200, 200)
            label = info.get("guest_id") or info.get("state", "?")
            text = f"#{track_id} {label} {info.get('confidence', 0):.2f}"
            if locked:
                text = f"#{track_id} ENROLLING {len(enrollment['embeddings'])}/10"
            cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
            cv2.putText(frame, text, (x1, max(15, y1 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)
            if index < len(faces) and faces[index] is not None:
                cv2.putText(frame, "face", (x1 + 4, y2 - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)

        header = ("ENROLLING " + enrollment["guest_id"] if enrollment
                  else f"e = enroll guest_{next_guest} | r = reset | q = quit")
        cv2.putText(frame, header, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        for row, message in enumerate(node.messages[-3:]):
            cv2.putText(frame, message[:80], (8, 460 - 20 * (2 - row)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 0), 1)
        cv2.imshow("Receptionist enrollment (webcam)", frame)

        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            break
        if key == ord("r"):
            node.identity_manager = GuestIdentityManager()
            node.identity_enrollment = None
            next_guest = 1
            node.messages.append("Reset all guests")
        if key == ord("e") and node.identity_enrollment is None:
            guest_id = f"guest_{next_guest}"
            next_guest += 1
            node.identity_enrollment = {
                "guest_id": guest_id, "track_id": None, "target_track_id": None,
                "embeddings": [], "faces": [], "timeout": ENROLL_TIMEOUT,
                "last_sample_at": 0.0, "last_seen_at": now, "started_at": now,
                "excluded_track_ids": set(node.identity_manager.track_to_guest)
                & {p[4] for p in people},
            }
            node.messages.append(f"{guest_id}: enrolling nearest new person facing camera")
            print(node.messages[-1])

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
