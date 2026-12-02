"""Offline full-flow check of run_receptionist1 with a fake robot (no ROS, no hardware).

Plays both guests through the real task code with scripted speech and fake
navigation / vision / arm, and checks the order of actions, what is said and
that failures never stop the task.

    python -m robo_cup_robot.task_manager.test_flow_sim
"""

import tempfile
from pathlib import Path

import robo_cup_robot.task_manager.main as task

LOG = []


class FakeArm:
    def __init__(self):
        self.phase = "WAIT_SEAT"

    def available(self):
        return True

    def status(self):
        return {"phase": self.phase}

    def wait_homed(self, timeout=0):
        return True

    def point_at_seat(self, timeout=40):
        LOG.append("ARM point")
        self.phase = "DONE"
        return True, "pointing_done"

    def retract(self, timeout=120):
        if self.phase == "DONE":
            LOG.append("ARM retract")
            self.phase = "WAIT_SEAT"
        return True, "ok"


class FakeMonitor:
    def __init__(self, fail_nav=(), fail_enroll=(), describe=True):
        self.arm = FakeArm()
        self.gazing = None
        self.fail_nav, self.fail_enroll, self.describe = set(fail_nav), set(fail_enroll), describe
        self.enrolled, self.desc_requested = set(), set()

    def wait_for_identity_ready(self, timeout=0):
        return True

    def wait_for_navigation(self, timeout=0):
        return True

    def navigate_to_pose(self, x, y, yaw, timeout=180):
        assert self.gazing is None, "navigation started while gaze was still steering"
        name = {id(task.DOOR_POSE): "door", id(task.TABLE_POSE): "table",
                id(task.TABLE_BACKWARD_POSE): "table-backward",
                id(task.SEATING_AREA_POSE): "seats"}
        target = next((n for pose, n in ((task.DOOR_POSE, "door"), (task.TABLE_POSE, "table"),
                                         (task.TABLE_BACKWARD_POSE, "table-backward"),
                                         (task.SEATING_AREA_POSE, "seats"))
                       if pose == {"x": x, "y": y, "yaw": yaw}), "?")
        ok = target not in self.fail_nav
        LOG.append(f"NAV {target}{'' if ok else ' FAILED'}")
        return ok

    def start_enrollment(self, guest_id, timeout=35):
        LOG.append(f"ENROLL start {guest_id} (background)")
        return True

    def enrollment_result(self, guest_id, timeout=0):
        if guest_id in self.fail_enroll:
            return False
        self.enrolled.add(guest_id)
        return True

    def enroll_guest_identity(self, guest_id, timeout=35, tracker_id=None):
        LOG.append(f"ENROLL retry {guest_id}")
        return guest_id not in self.fail_enroll

    def start_gaze(self, guest_id):
        self.gazing = guest_id
        LOG.append(f"GAZE on {guest_id}")

    def stop_gaze(self):
        if self.gazing:
            LOG.append("GAZE off")
        self.gazing = None

    def request_guest_description(self, guest_id):
        LOG.append(f"VLM describe {guest_id} (background)")
        self.desc_requested.add(guest_id)
        return True

    def guest_description(self, guest_id, timeout=0):
        if not self.describe or guest_id not in self.desc_requested:
            return None
        return {"features": {"shirt_color": "gray", "glasses": "no", "hair_color": "black",
                             "clothing_pattern": "graphic T"}}

    def face_and_enroll_host(self, host_id, timeout=35):
        LOG.append("HOST enroll")
        return True

    def guest_blocking_seats(self, guest_id):
        return False

    def get_available_seat(self, timeout=0):
        return {"id": "seat_1", "type": "chair", "status": "empty seat",
                "center_pixel_x": 500, "image_width": 640}

    def scan_for_seat(self):
        return None

    def face_seat(self, seat):
        LOG.append("BASE face seat")

    def wait_for_guest_sitting(self, guest_id, seat, timeout=20):
        return True

    def match_people_to_guests(self, guest_ids, duration=2.0):
        return {g: f"track_{g}" for g in guest_ids}

    def face_guest_once(self, guest_id, timeout=10, track_id=None, start_deg=8.0):
        LOG.append(f"BASE face {guest_id}")
        return True


class FakeMouth:
    def speak(self, text, *args, **kwargs):
        LOG.append(f'SAY "{text}"')

    def beep(self):
        pass


class FakeRecorder:
    def __init__(self):
        self.dir = tempfile.mkdtemp()

    def calibrate(self):
        pass

    def record(self, name):
        path = Path(self.dir) / name
        path.write_text("x")
        return str(path)


class FakeScribe:
    def __init__(self, answers):
        self.answers = list(answers)

    def listen(self, filename, hint=None):
        text = self.answers.pop(0) if self.answers else ""
        LOG.append(f"  guest: {text}")
        return text


def run(name, answers, **monitor_kwargs):
    LOG.clear()
    ids = iter(["guest_1", "guest_2"])
    task.next_guest_id = lambda: next(ids)
    task.save_guest_record = lambda **kw: None
    task.scan_drinks = lambda: {"coffee": "left", "green tea": "center", "mineral water": "right"}
    task.ARM_POINT_HOLD_S = 0.0
    task.VLM_PHOTO_SETTLE_S = 0.0
    task.load_host = lambda: {"name": "Jordan", "drink": "water", "interest": "football"}
    monitor = FakeMonitor(**monitor_kwargs)
    task.run_receptionist1(FakeRecorder(), FakeScribe(answers), FakeMouth(), monitor)
    print(f"\n===== {name} =====")
    for line in LOG:
        print("  " + line)
    return list(LOG)


def check(label, ok):
    print(f"{'PASS' if ok else 'FAIL'}  {label}")
    return ok


HAPPY = ["My name is Alex", "yes", "football", "yes", "coffee", "yes",
         "My name is Sam", "yes", "playing football", "yes", "tea", "yes"]


def main():
    results = []
    log = run("normal run", HAPPY)
    text = "\n".join(log)
    results += [
        check("both guests greeted and introduced", 'SAY "Alex, this is Sam.' in text and 'SAY "Sam, this is Alex.' in text),
        check("enrollment runs in the background during the name chat",
              log.index("ENROLL start guest_1 (background)") < log.index("  guest: My name is Alex")),
        check("interest asked at the door for both guests",
              text.count('SAY "What is your interest?') == 2
              and min(i for i, l in enumerate(log) if l.startswith('SAY "What is your interest?'))
              < log.index("NAV table")),
        check("drinks scanned before turning to the guest; one turn",
              text.count("NAV table-backward") == 2 and "Your favorite drink, coffee, is on the left" in text
              and "Your favorite drink, green tea, is in the center" in text),
        check("guest 1 described to guest 2 before the living room",
              'about Alex' in text and log.index([l for l in log if 'about Alex' in l][0])
              < len(log) - log[::-1].index("NAV seats") - 1),
        check("arm points, retracts before turning to the guest",
              text.count("ARM point") == 2 and text.count("ARM retract") == 2),
        check("turns to each guest when introducing", "BASE face guest_2\n" in text + "\n" and "BASE face guest_1" in text),
        check("similarity bonus spoken", "both enjoy football" in text),
    ]

    # Guest 1: name ok, then silence for all 3 interest and 3 drink attempts.
    log = run("things go wrong", ["My name is Alex", "yes", "", "", "", "", "", "",
                                   "My name is Sam", "yes", "chess", "yes", "tea", "yes"],
              fail_nav={"table"}, fail_enroll={"guest_1"}, describe=False)
    text = "\n".join(log)
    results += [
        check("table drive failed but the task went on", "NAV table FAILED" in text and "NAV seats" in text),
        check("guest 1 not enrolled: no VLM request, no facing, still introduced",
              "VLM describe guest_1" not in text and 'SAY "Sam, this is Alex.' in text
              and "BASE face guest_1" not in text),
        check("unconfirmed interest/drink: nothing invented", 'SAY "Sam, this is Alex."' in text),
        check("guest 2 still fully handled", 'SAY "Alex, this is Sam. Sam likes green tea and is interested in chess."' in text),
    ]
    print(f"\n{sum(results)}/{len(results)} checks passed")


if __name__ == "__main__":
    main()
