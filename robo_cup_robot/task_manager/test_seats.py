"""Guided live test of the Receptionist free-seat logic with two helpers (A and B).

Walks through RoboCup-style seating scenarios. For each one it tells you how to
set up the people/chairs, waits for you to press Enter, watches the vision
node's seat output, and reports:
  * every chair's status (empty / occupied / uncertain), distance and side
  * which seat the task would offer and what the robot would say
  * WHY nothing was offered, if nothing was
  * automatic PASS/FAIL against the expected occupied count / offer
  * your own y/n verdict (e.g. "was the offered chair really free?")
An annotated snapshot per scenario and a summary report are saved.

Needs the RealSense driver and the receptionist vision node running, robot
facing the chairs. Navigation is not needed.

    python -m robo_cup_robot.task_manager.test_seats --chairs 3
"""

import argparse
import json
import threading
import time
from datetime import datetime
from pathlib import Path

import cv2

from robo_cup_robot.vision.image_utils import image_msg_to_numpy
from robo_cup_robot.vision.receptionist_monitor import ReceptionistMonitor

OUT_DIR = Path(__file__).resolve().parents[2] / "seat_test_results"
SETTLE_S = 4.0    # let the 1 s debounce + 3 s publish interval catch up
OBSERVE_S = 7.0   # then watch this long and use the latest stable snapshot


def scenarios(chairs):
    """RoboCup Receptionist seating situations that two helpers can set up."""
    return [
        {"name": "All chairs empty",
         "setup": f"{chairs} empty chairs in view. A and B stand OUT of the camera view.",
         "occupied": 0, "offer": True},
        {"name": "Host sitting",
         "setup": "A sits on one chair (the host). B stays out of view.",
         "occupied": 1, "offer": True},
        {"name": "Standing person beside a chair",
         "setup": "A stays seated. B stands BESIDE an empty chair (not in front of it).",
         "occupied": 1, "offer": True,
         "ask": "Standing people must not make a chair occupied. Correct?"},
        {"name": "Standing person blocking a chair",
         "setup": "A stays seated. B stands directly IN FRONT of an empty chair, hiding most of it.",
         "occupied": 1, "offer": True,
         "ask": "Did it avoid offering the chair B is blocking?"},
        {"name": "Two people sitting",
         "setup": "A and B both sit, on different chairs.",
         "occupied": 2, "offer": chairs > 2},
        {"name": "Sitting on the edge / leaning",
         "setup": "A stays seated. B perches on the front edge of a chair, or leans on its back.",
         "occupied": None, "offer": None,
         "ask": "Did B's chair get a sensible status (occupied or uncertain, never offered)?"},
        {"name": "Person leaves a chair",
         "setup": "B stands up and walks out of view. A stays seated.",
         "occupied": 1, "offer": True,
         "ask": "Did B's chair go back to empty?"},
        {"name": "Guests switch places",
         "setup": "A and B both sit, then SWAP chairs. Press Enter once they are seated again.",
         "occupied": 2, "offer": chairs > 2},
        {"name": "Referee adds a chair",
         "setup": "A stays seated, B out of view. Add one more empty chair in view.",
         "occupied": 1, "offer": True, "chairs": chairs + 1},
        {"name": "Every chair taken",
         "setup": "Leave exactly 2 chairs in view. A and B sit on them.",
         "occupied": 2, "offer": False, "chairs": 2},
    ]


class Snapshotter:
    """Keep the latest camera frame for annotated snapshots."""

    def __init__(self, ros_node):
        from sensor_msgs.msg import Image
        self.frame = None
        self.lock = threading.Lock()
        ros_node.create_subscription(Image, "/camera/camera/color/image_raw", self._on_image, 2)

    def _on_image(self, message):
        try:
            frame = image_msg_to_numpy(message, "bgr8")
        except ValueError:
            return
        with self.lock:
            self.frame = frame

    def save(self, path, seats, people, offered_id):
        with self.lock:
            frame = None if self.frame is None else self.frame.copy()
        if frame is None:
            return False
        colors = {"empty seat": (0, 200, 0), "occupied seat": (0, 0, 255), "uncertain seat": (0, 200, 255)}
        for person in people:
            x1, y1, x2, y2 = person.get("bbox", (0, 0, 0, 0))
            cv2.rectangle(frame, (x1, y1), (x2, y2), (255, 120, 0), 1)
            cv2.putText(frame, f"{person.get('posture', '?')}", (x1, max(12, y1 - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 120, 0), 1)
        for seat in seats:
            x1, y1, x2, y2 = seat["bbox"]
            color = colors.get(seat.get("status"), (200, 200, 200))
            thick = 4 if seat.get("id") == offered_id else 2
            cv2.rectangle(frame, (x1, y1), (x2, y2), color, thick)
            label = f"{seat.get('id')} {seat.get('status', '?').split()[0]} {seat.get('distance_meters', 0):.1f}m"
            if seat.get("id") == offered_id:
                label += " OFFER"
            cv2.putText(frame, label, (x1, min(frame.shape[0] - 6, y2 + 16)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
        cv2.imwrite(str(path), frame)
        return True


def side_of(seat):
    relative = int(seat.get("center_pixel_x", 320)) / max(1, int(seat.get("image_width", 640)))
    return "on my left" if relative < 1 / 3 else "on my right" if relative > 2 / 3 else "in front of me"


def why_no_offer(seats):
    if not seats:
        return "no chairs detected at all (out of view, or detector confidence < 0.75)"
    reasons = []
    for seat in seats:
        status = seat.get("status", "?")
        distance = float(seat.get("distance_meters", 0.0))
        if status == "empty seat" and distance <= 0.0:
            reasons.append(f"{seat['id']} empty but no depth reading")
        elif status == "empty seat" and distance > 5.0:
            reasons.append(f"{seat['id']} empty but {distance:.1f} m away (> 5 m)")
        else:
            reasons.append(f"{seat['id']} {status}")
    if all(seat.get("status") == "occupied seat" for seat in seats):
        return "every visible chair is occupied"
    return "no usable empty chair: " + "; ".join(reasons)


def observe(monitor):
    """Wait for fresh vision messages and return the latest seats/people snapshot."""
    time.sleep(SETTLE_S)
    deadline = time.monotonic() + OBSERVE_S
    seats = people = None
    while time.monotonic() < deadline:
        with monitor._lock:
            fresh = time.monotonic() - monitor._last_vision_message_at <= 6.0
            if fresh and monitor._seats is not None:
                seats, people = list(monitor._seats), list(monitor._people or [])
        time.sleep(0.5)
    return seats, people


def run_scenario(monitor, snap, index, scenario, chairs, out_dir):
    expected_chairs = scenario.get("chairs", chairs)
    print("\n" + "=" * 70)
    print(f"[{index}] {scenario['name']}")
    print(f"    SETUP: {scenario['setup']}")
    if input("    Press Enter when ready (or 's' to skip): ").strip().lower() == "s":
        return {"name": scenario["name"], "result": "SKIPPED"}
    print("    Watching the seats...")
    seats, people = observe(monitor)
    if seats is None:
        print("    !! No fresh vision data. Is the vision node running?")
        return {"name": scenario["name"], "result": "NO DATA"}

    offered = monitor.get_available_seat(timeout=0.0)
    counts = {status: sum(1 for s in seats if s.get("status") == status)
              for status in ("empty seat", "occupied seat", "uncertain seat")}
    for seat in sorted(seats, key=lambda s: s.get("center_pixel_x", 0)):
        print(f"    {seat.get('id'):>8}  {seat.get('status', '?'):15} "
              f"{float(seat.get('distance_meters', 0)):.2f} m  {side_of(seat)}")
    sitting = sum(1 for p in people if p.get("posture") == "sitting")
    print(f"    people seen: {len(people)} ({sitting} sitting)")
    if offered:
        print(f"    OFFER -> {offered['id']}: \"Please take the free seat {side_of(offered)}.\"")
        reason = None
    else:
        reason = why_no_offer(seats)
        print(f"    OFFER -> none. Why: {reason}")

    checks = []
    if len(seats) != expected_chairs:
        checks.append(f"saw {len(seats)} chairs, expected {expected_chairs}")
    if scenario["occupied"] is not None and counts["occupied seat"] != scenario["occupied"]:
        checks.append(f"{counts['occupied seat']} occupied, expected {scenario['occupied']}")
    if scenario["offer"] is True and not offered:
        checks.append("expected a free seat to be offered")
    if scenario["offer"] is False and offered:
        checks.append("offered a seat although all should be taken")
    if offered and offered.get("status") != "empty seat":
        checks.append("offered seat is not marked empty")
    auto = "PASS" if not checks else "FAIL: " + "; ".join(checks)
    print(f"    AUTO: {auto}")

    human = None
    if scenario.get("ask"):
        human = input(f"    YOU: {scenario['ask']} [y/n] ").strip().lower().startswith("y")
    elif offered:
        human = input("    YOU: Is the offered chair really free and on the side it said? [y/n] "
                      ).strip().lower().startswith("y")

    image = out_dir / f"{index:02d}_{scenario['name'].lower().replace(' ', '_').replace('/', '')}.jpg"
    if snap.save(image, seats, people, offered.get("id") if offered else None):
        print(f"    snapshot: {image}")
    return {
        "name": scenario["name"], "auto": auto, "you": human,
        "result": "PASS" if auto == "PASS" and human is not False else "FAIL",
        "counts": counts, "offered": offered.get("id") if offered else None,
        "offer_side": side_of(offered) if offered else None, "no_offer_reason": reason,
        "seats": seats,
    }


def guided_sit(monitor, offered_wrong):
    """Full task flow: enroll B, offer a seat, confirm B sits there (or not)."""
    title = ("B sits in a DIFFERENT chair (still counts)" if offered_wrong
             else "B sits in the offered chair")
    print("\n" + "=" * 70)
    print(f"[flow] {title}")
    print("    SETUP: A seated (host). B stands ~1.5 m in front, facing the camera.")
    if input("    Press Enter when ready (or 's' to skip): ").strip().lower() == "s":
        return {"name": title, "result": "SKIPPED"}
    guest_id = f"seat_test_{int(time.time())}"
    print("    Enrolling B (look at the camera)...")
    if not monitor.enroll_guest_identity(guest_id, timeout=35.0):
        return {"name": title, "result": "FAIL", "auto": "enrollment failed"}
    seat = monitor.get_available_seat(timeout=8.0)
    if seat is None:
        return {"name": title, "result": "FAIL", "auto": "no seat offered"}
    where = side_of(seat)
    instruction = "a DIFFERENT free chair" if offered_wrong else f"the chair {where}"
    monitor.face_seat(seat)
    print(f"    Robot turned to face it and says: \"Please take the free seat in front of me.\" ({where} before turning)")
    print(f"    -> B: sit on {instruction} now.")
    # The task now accepts any chair (RoboCup scores offering a free seat).
    confirmed = monitor.wait_for_guest_sitting(guest_id, None, timeout=20.0)
    expected = True
    auto = "PASS" if confirmed == expected else (
        f"FAIL: confirmation returned {confirmed}, expected {expected}")
    print(f"    wait_for_guest_sitting -> {confirmed}.  AUTO: {auto}")
    return {"name": title, "auto": auto, "result": "PASS" if auto == "PASS" else "FAIL",
            "offered": seat.get("id"), "offer_side": where}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--chairs", type=int, default=3, help="chairs in view at the start")
    parser.add_argument("--no-flow", action="store_true", help="skip the enroll-and-sit flow tests")
    args = parser.parse_args()

    monitor = ReceptionistMonitor()
    if not monitor.start():
        raise SystemExit("ROS monitor did not start")
    snap = Snapshotter(monitor._node)
    print("Waiting for the vision node...")
    if not monitor.wait_for_identity_ready(timeout=60.0):
        raise SystemExit("Vision node not ready (camera + vision node running?)")

    out_dir = OUT_DIR / datetime.now().strftime("%Y%m%d_%H%M%S")
    out_dir.mkdir(parents=True, exist_ok=True)
    results = [run_scenario(monitor, snap, i, s, args.chairs, out_dir)
               for i, s in enumerate(scenarios(args.chairs), 1)]
    if not args.no_flow:
        results.append(guided_sit(monitor, offered_wrong=False))
        results.append(guided_sit(monitor, offered_wrong=True))

    print("\n" + "=" * 70 + "\nSUMMARY")
    for item in results:
        detail = item.get("auto", "")
        if item.get("you") is False:
            detail += " | you said NO"
        print(f"  {item['result']:8} {item['name']}  {detail if item['result'] != 'PASS' else ''}")
    (out_dir / "report.json").write_text(json.dumps(results, indent=2), encoding="utf-8")
    print(f"\nReport and snapshots: {out_dir}")
    monitor.stop()


if __name__ == "__main__":
    main()
