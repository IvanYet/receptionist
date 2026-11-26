"""Stage B: run only the task's real offer_seat() for an enrolled guest.

Each step tells you how to set up, waits for Enter, runs offer_seat() exactly as
the Receptionist task does (blocking check, find/scan, turn to face the seat,
speak, wait for the guest to sit), then prints the turns made, what was said
and whether seating was confirmed. You confirm by eye that the robot really
faced a free chair.

Needs: LiDAR bringup + wheel bridge + Nav2 (for the spin action), RealSense,
the vision node with the guest already enrolled (enroll_guest.py).

    python -m robo_cup_robot.task_manager.test_offer_seat --guest guest_1
"""

import argparse
import json
import math
import time
from datetime import datetime
from pathlib import Path

from robo_cup_robot.speech.mouth import Mouth
from robo_cup_robot.task_manager.main import offer_seat
from robo_cup_robot.vision.receptionist_monitor import ReceptionistMonitor

OUT_DIR = Path(__file__).resolve().parents[2] / "seat_test_results"

STEPS = [
    ("B1 face a chair",
     "Robot faces the chairs. A sits on the MIDDLE chair. Guest stands behind the robot.",
     "Did the robot turn to a FREE chair (not A's) and end up facing it?"),
    ("B2 scan for a seat",
     "Turn the robot ~90 deg away from the chairs (keyboard). A seated, guest behind the robot.",
     "Did it look around, find a free chair and face it?"),
    ("B2b no free seat",
     "Robot facing the chairs. Every chair in reach occupied or removed (A and someone sit, extra chair away).",
     "Did it look around, turn back and say 'please sit on any free seat'?"),
    ("B3 guest blocking",
     "Robot facing the chairs, A seated. Guest stands about 1 m directly in front of the robot.",
     "Did it ask the guest to stand behind it, then face a free chair?"),
    ("B4a sits in offered chair",
     "Robot facing the chairs, A seated, guest behind the robot. After it speaks: guest sits in the chair it faces.",
     "Did it confirm without a reminder?"),
    ("B4b sits in another chair",
     "Same, but after it speaks the guest sits in a DIFFERENT free chair.",
     "Did it still confirm?"),
    ("B4c does not sit",
     "Same, but the guest stays standing beside the chairs.",
     "Did it remind once, then give up without stopping the task?"),
]


class LoggingMouth:
    def __init__(self, mouth):
        self.mouth, self.said = mouth, []

    def speak(self, text, *args, **kwargs):
        print(f"    ROBOT SAYS: {text}")
        self.said.append(text)
        self.mouth.speak(text, *args, **kwargs)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--guest", default="guest_1")
    parser.add_argument("--only", help="run only steps whose name starts with this, e.g. B1")
    args = parser.parse_args()

    monitor = ReceptionistMonitor()
    if not monitor.start():
        raise SystemExit("ROS monitor did not start")
    if not monitor.wait_for_identity_ready(timeout=60.0):
        raise SystemExit("Vision node not ready")
    if not monitor.wait_for_navigation(timeout=30.0):
        raise SystemExit("Nav2 not ready (needed for turning)")

    turns = []
    original_spin = monitor._spin_by

    def logged_spin(angle, timeout=25.0):
        ok = original_spin(angle, timeout)
        turns.append((round(math.degrees(angle), 1), ok))
        print(f"    TURN {math.degrees(angle):+.1f} deg -> {'ok' if ok else 'FAILED'}")
        return ok

    monitor._spin_by = logged_spin
    mouth = LoggingMouth(Mouth())

    results = []
    for name, setup, question in STEPS:
        if args.only and not name.startswith(args.only):
            continue
        print("\n" + "=" * 70 + f"\n{name}\n    SETUP: {setup}")
        if input("    Enter to run, 's' to skip: ").strip().lower() == "s":
            results.append({"step": name, "result": "SKIPPED"})
            continue
        turns.clear()
        mouth.said.clear()
        started = time.monotonic()
        seated = offer_seat(1, args.guest, mouth, monitor)
        elapsed = time.monotonic() - started
        print(f"    seated confirmed: {seated}   time: {elapsed:.1f}s   turns: {turns}")
        ok = input(f"    YOU: {question} [y/n] ").strip().lower().startswith("y")
        results.append({"step": name, "result": "PASS" if ok else "FAIL", "seated": seated,
                        "turns_deg": turns[:], "said": mouth.said[:], "seconds": round(elapsed, 1)})

    print("\n" + "=" * 70 + "\nSUMMARY")
    for item in results:
        extra = "" if item["result"] == "SKIPPED" else (
            f"seated={item['seated']} turns={item['turns_deg']} {item['seconds']}s")
        print(f"  {item['result']:8} {item['step']:28} {extra}")
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    path = OUT_DIR / f"offer_seat_{datetime.now():%Y%m%d_%H%M%S}.json"
    path.write_text(json.dumps(results, indent=2), encoding="utf-8")
    print(f"\nReport: {path}")
    monitor.stop()


if __name__ == "__main__":
    main()
