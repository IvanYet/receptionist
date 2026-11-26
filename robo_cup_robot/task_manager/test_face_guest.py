"""Enroll one guest, then keep the robot turned toward them (no speech, no driving).

Needs the camera topics, the receptionist vision node and something on /cmd_vel
(the real base, or Gazebo). Move left/right and watch the turn commands.

    python -m robo_cup_robot.task_manager.test_face_guest --seconds 60
"""

import argparse
import time

from robo_cup_robot.vision.receptionist_monitor import ReceptionistMonitor


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--guest", default="guest_1")
    parser.add_argument("--seconds", type=float, default=60.0)
    parser.add_argument("--after-seated", action="store_true",
                        help="wait until the guest sits on an occupied chair, then turn to face them once")
    parser.add_argument("--loop", action="store_true",
                        help="with --after-seated: repeat every time the guest sits down again")
    parser.add_argument("--no-enroll", action="store_true",
                        help="guest is already enrolled in the running vision node")
    args = parser.parse_args()

    monitor = ReceptionistMonitor()
    if not monitor.start():
        raise SystemExit("ROS monitor did not start")
    print("Waiting for the vision node's identity model...")
    if not monitor.wait_for_identity_ready(timeout=120.0):
        raise SystemExit("Vision node not ready (is it running and receiving camera images?)")

    if args.no_enroll:
        face(monitor, args)
        monitor.stop()
        return

    print("Waiting for someone to stand in front of the camera...")
    deadline = time.monotonic() + 120.0
    while time.monotonic() < deadline:
        with monitor._lock:
            seen = len(monitor._fast_people)
        if seen:
            break
        time.sleep(0.2)
    else:
        raise SystemExit("Nobody appeared in front of the camera within 2 minutes")
    print(f"Person seen. Enrolling {args.guest}: face the camera and turn your head slowly.")
    if not monitor.enroll_guest_identity(args.guest, timeout=35.0):
        raise SystemExit("Enrollment failed")
    face(monitor, args)


def face(monitor, args):
    if args.after_seated:
        round_number = 0
        try:
            while True:
                round_number += 1
                print(f"\n[{round_number}] Waiting for {args.guest} to sit (chair must show occupied)...")
                if not monitor.wait_for_guest_sitting(args.guest, None, timeout=60.0):
                    print("    Seating was not confirmed within 60 s; not turning.")
                    if not args.loop:
                        return
                    continue
                print(f"    {args.guest} is seated on an occupied chair. Turning to face them.")
                print(f"    Centred: {monitor.face_guest_once(args.guest)}")
                if not args.loop:
                    return
                # Do not react again until the guest has left this seat.
                print("    Holding still until the guest gets up...")
                while monitor.wait_for_guest_sitting(args.guest, None, timeout=2.5):
                    pass
                print("    Guest is up / moving. Not turning while they walk.")
        except KeyboardInterrupt:
            print("\nStopped.")
        return
    print(f"Waiting for {args.guest} to be recognised in view (up to 60 s)...")
    deadline = time.monotonic() + 60.0
    while time.monotonic() < deadline:
        with monitor._lock:
            seen = [p for p in monitor._fast_people if p.get("guest_id") == args.guest]
        if seen:
            break
        time.sleep(0.2)
    else:
        print(f"{args.guest} was never recognised. Is the vision node still the one that enrolled them?")
        return
    print(f"Facing {args.guest} for {args.seconds:.0f}s. Step left and right.")
    last_print = 0.0

    def show(speed, status):
        nonlocal last_print
        if time.monotonic() - last_print >= 0.3:
            last_print = time.monotonic()
            direction = "LEFT " if speed > 0 else "RIGHT" if speed < 0 else "hold "
            print(f"  turn {direction} {speed:+.2f} rad/s   ({status})")

    centred = monitor.face_guest(args.guest, duration=args.seconds, on_command=show)
    print(f"Done. Centred at least once: {centred}")
    monitor.stop()


if __name__ == "__main__":
    main()
