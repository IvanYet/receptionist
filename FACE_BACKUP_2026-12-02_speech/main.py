import json
import os
import re
import time
from datetime import datetime
from pathlib import Path
from robo_cup_robot.speech.ear import Ear
from robo_cup_robot.speech.mouth import Mouth
from robo_cup_robot.speech.whisper import Scribe
from robo_cup_robot.speech.recorder import Recorder
from robo_cup_robot.task_1.receptionist1 import Receptionist1
from robo_cup_robot.vision.receptionist_monitor import ReceptionistMonitor
from robo_cup_robot.vision.drink_finder import drink_position, find_favorite_drink, scan_drinks

GUEST_RECORDS_FILE = Path(__file__).resolve().parents[1] / "task_1" / "guest_records.json"
HOST_FILE = Path(__file__).resolve().parents[1] / "task_1" / "host.json"
# --- WAYPOINTS: set these on the CURRENT map (receptionist_map) before a full run ---
DOOR_POSE = {"x": 1.9281, "y": -0.0031, "yaw": 0.0434}  # receptionist_map_v5 (mock arena entrance)
TABLE_POSE = {"x": 3.9051, "y": -0.1381, "yaw": -1.5906}  # receptionist_map_v5, faces the drinks
TABLE_BACKWARD_POSE = {
    "x": TABLE_POSE["x"],
    "y": TABLE_POSE["y"],
    "yaw": TABLE_POSE["yaw"] - 3.141592653589793,
}
ARM_POINT_HOLD_S = 2.5   # how long the arm holds the pointing pose after speaking
SEATING_AREA_POSE = {"x": 3.9833, "y": 1.9927, "yaw": 1.5378}  # receptionist_map_v5, faces the chairs

def timed(label, func, *args, **kwargs):
    started = time.perf_counter()
    try:
        return func(*args, **kwargs)
    finally:
        print(f"[TIMING] {label}: {time.perf_counter() - started:.2f}s")


# FACE (1 Dec, additive): Wei Heng V3.2 yellow face on the mini screen (robo_cup_robot/face).
# Fire-and-forget telemetry only: the task never waits for, or depends on, the face.
_FACE = None               # set in main() to ReceptionistMonitor.face
_FACE_TASK_ACTIVE = False  # True between start:receptionist and its terminal event
_FACE_PROCESS = None


def _face(expression=None, event=None):
    global _FACE_TASK_ACTIVE
    if event and event.startswith("start:"):
        _FACE_TASK_ACTIVE = True
    elif event:
        _FACE_TASK_ACTIVE = False
    if _FACE is not None:
        _FACE(expression=expression, event=event)


def _start_face():
    """Start exactly one face process (skipped if one already runs or RECEPTIONIST_FACE=0)."""
    import atexit
    import subprocess
    if os.environ.get("RECEPTIONIST_FACE", "1") == "0":
        print("[FACE] Disabled (RECEPTIONIST_FACE=0)")
        return None
    running = subprocess.run(["pgrep", "-f", "weiheng_face_bridge.face_node"],
                             capture_output=True, text=True).stdout.split()
    if running:
        print(f"[FACE] A face is already running (pid {' '.join(running)}); not starting another")
        return None
    helper = Path(__file__).resolve().parents[1] / "face_on_mini.py"
    try:
        process = subprocess.Popen(["/usr/bin/python3", str(helper)])
    except Exception as exc:
        print(f"[FACE] Could not start the face: {exc}")
        return None
    print(f"[FACE] Started the face display (pid {process.pid})")
    atexit.register(_stop_face)
    return process


def _publish_face_event_fresh(event, wait_s=1.5):
    """Publish one face task event from a new ROS context (used at exit only)."""
    global _FACE_TASK_ACTIVE
    _FACE_TASK_ACTIVE = False
    try:
        import rclpy
        from rclpy.context import Context
        from std_msgs.msg import String
        context = Context()
        rclpy.init(context=context)
        node = rclpy.create_node("receptionist_face_exit", context=context)
        publisher = node.create_publisher(String, "/robot/face/task_event", 10)
        deadline = time.monotonic() + wait_s
        while publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
            time.sleep(0.05)
        publisher.publish(String(data=event))
        time.sleep(0.3)  # let it leave before the context closes
        node.destroy_node()
        rclpy.shutdown(context=context)
        print(f"[FACE] Sent {event} on exit")
    except Exception as exc:
        print(f"[FACE] Could not send {event} on exit: {exc}")


def _stop_face():
    """On exit (Ctrl+C or crash) mid-task: cancel:receptionist, then close the face."""
    import signal
    import subprocess
    if _FACE_TASK_ACTIVE:
        try:
            import rclpy
            ros_up = rclpy.ok()
        except Exception:
            ros_up = False
        if ros_up:
            _face(event="cancel:receptionist")
            time.sleep(0.2)  # let the event leave before the face closes
        else:
            # Ctrl+C: rclpy's own SIGINT handler has already shut the task's ROS
            # context down, so send the event over a fresh, short-lived one.
            _publish_face_event_fresh("cancel:receptionist")
    process = _FACE_PROCESS
    if process is not None and process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            process.terminate()

def main():
    print("--- SYSTEM STARTUP ---")
    
    # Initialize speech and language components.
    ear = timed("Load wake-word detector", Ear)
    mouth = timed("Load speech output", Mouth)
    scribe = timed("Load transcription model", Scribe)
    recorder = timed("Load recorder and VAD", Recorder)
    # This ROS node provides the Nav2 action client used by the receptionist flow.
    receptionist_monitor = ReceptionistMonitor()
    receptionist_monitor.start()
    # FACE (1 Dec, additive): publishers live on the monitor's existing node.
    global _FACE, _FACE_PROCESS
    _FACE = getattr(receptionist_monitor, "face", None)
    _FACE_PROCESS = _start_face()
    # Optional standalone arm (navigation/src/receptionist_arm). Only publishes
    # its supervision topics; the arm node alone owns the arm serial port.
    if receptionist_monitor._node is not None:
        try:
            from robo_cup_robot.task_manager.arm_interface import ArmSupervisor
            receptionist_monitor.arm = ArmSupervisor(receptionist_monitor._node)
            # The arm homes on its own now, while the robot waits for the test
            # to start (test time only runs once the first guest enters).
            import threading
            threading.Thread(
                target=lambda: print(f"[ARM] Homed before the task: "
                                     f"{receptionist_monitor.arm.wait_homed(240.0)}"),
                daemon=True).start()
        except Exception as exc:
            print(f"[ARM] Arm supervision unavailable; continuing without pointing: {exc}")

    timed("Speak startup message", mouth.speak, "System online.")
    print("--- READY ---")

    while True:
        if timed("Wait for wake word", ear.wait_for_wake_word):
            # For this receptionist prototype, the wake word starts the flow.
            run_receptionist1(recorder, scribe, mouth, receptionist_monitor)
            print("--- WAITING ---")


def run_receptionist1(recorder, scribe, mouth, receptionist_monitor=None):
    """Welcome two guests, escort them through the task, and introduce them.

    RoboCup scores each guest separately, so a failed step is reported and
    skipped; it never ends the whole task.
    """
    _face(event="start:receptionist")  # FACE: wake word heard, the task starts -> smile
    if receptionist_monitor is None:
        mouth.speak("I cannot start the receptionist task because navigation is unavailable.")
        _face(event="fail:receptionist")  # FACE
        return

    if not receptionist_monitor.wait_for_identity_ready(timeout=60.0):
        mouth.speak("Guest identity vision is not ready. Please check the camera and OSNet model.")
        _face(event="fail:receptionist")  # FACE
        return

    if not receptionist_monitor.wait_for_navigation(timeout=30.0):
        mouth.speak("Navigation is not ready. Please check Nav2 and try again.")
        _face(event="fail:receptionist")  # FACE
        return
    # The arm homes on its own right after startup (before the test clock runs).
    # If it is somehow still homing, wait: it fails closed if the base moves.
    arm = getattr(receptionist_monitor, "arm", None)
    if arm is not None and arm.available():
        homed = timed("Arm homing", arm.wait_homed, 180.0)
        print(f"[RECEPTIONIST1] Arm homed: {homed} (status {arm.status()})")
    mouth.speak("I am going to the door.")
    drive(receptionist_monitor, "Navigate to door", DOOR_POSE)

    guests = []
    host_registration = {
        "enrolled": False,
        "guest_id": f"host_{int(time.time())}",
    }
    for guest_number in (1, 2):
        if guest_number == 2:
            mouth.speak("I will return to welcome the next guest.")
            drive(receptionist_monitor, "Return to door for second guest", DOOR_POSE)
        try:
            guest = welcome_and_escort_guest(
                guest_number, recorder, scribe, mouth, receptionist_monitor,
                host_registration=host_registration,
                first_guest=guests[0] if guests else None,
            )
        except Exception as exc:  # never lose the other guest's points
            print(f"[RECEPTIONIST1] Guest {guest_number} step failed: {exc}")
            receptionist_monitor.stop_gaze()
            guest = None
        if guest is not None:
            guests.append(guest)

    introduce_guests(guests, mouth, receptionist_monitor)
    # FACE: the last introduction has finished playing (speak() blocks) -> sleep.
    _face(event="complete:receptionist")


def drive(receptionist_monitor, label, pose, retries=1):
    """Navigate with one retry. Returns success; the caller carries on either way."""
    receptionist_monitor.stop_gaze()  # gaze and Nav2 both command /cmd_vel
    for attempt in range(retries + 1):
        if timed(label, receptionist_monitor.navigate_to_pose, **pose):
            return True
        print(f"[RECEPTIONIST1] {label} failed (attempt {attempt + 1})")
    return False


def ask_name(guest_number, recorder, scribe, mouth, max_rounds=8):
    """Name dialogue with the spelled-out confirmation. Returns the name or None."""
    task = Receptionist1()
    recorder.calibrate()
    mouth.speak(task.start())
    for _ in range(max_rounds):
        if task.complete:
            break
        filename = listen(mouth, recorder, "Record receptionist response")
        if not filename:
            recorder.calibrate()
            mouth.speak("I didn't hear you. What is your name?")
            continue
        try:
            _face("normal")  # FACE: recording ended, transcribing -> loading
            guest_text = timed("Transcribe receptionist response", scribe.listen, filename)
            _face("smile")  # FACE: transcript ready
            print(f"[RECEPTIONIST1 GUEST {guest_number}]: {guest_text}")
            reply = task.respond(guest_text)
            if reply:
                reply = normalize_spelling_for_speech(reply)
                if not task.complete:
                    recorder.calibrate()
                timed("Speak receptionist response", speak_receptionist_reply, mouth, reply)
        except Exception as exc:
            _face("smile")  # FACE: transcription/reply error, back to smiling before the retry
            print(f"[RECEPTIONIST1 ERROR] {exc}")
            recorder.calibrate()
            mouth.speak("Sorry, could you please repeat that?")
        finally:
            if os.path.exists(filename):
                os.remove(filename)
    return task.confirmed_name


def welcome_and_escort_guest(
    guest_number,
    recorder,
    scribe,
    mouth,
    receptionist_monitor,
    host_registration=None,
    first_guest=None,
):
    """Collect one guest's details, show the drinks, and escort them to the seating area."""
    # Door: enroll in the background while talking, looking at the guest.
    guest_id = next_guest_id()
    enrolling = receptionist_monitor.start_enrollment(guest_id, timeout=60.0)
    receptionist_monitor.start_gaze(guest_id)
    name = ask_name(guest_number, recorder, scribe, mouth)
    print(f"[RECEPTIONIST1] Guest {guest_number} name: {name}")

    enrolled = enrolling and receptionist_monitor.enrollment_result(guest_id, timeout=3.0)
    if not enrolled:
        mouth.speak("Please look at me for a moment so I can remember you.")
        if enrolling and receptionist_monitor.enrollment_result(guest_id, timeout=0.0) is None:
            enrolled = receptionist_monitor.enrollment_result(guest_id, timeout=15.0)
        if not enrolled:
            enrolled = receptionist_monitor.enroll_guest_identity(guest_id, timeout=25.0)
    print(f"[RECEPTIONIST1] Guest {guest_number} enrolled: {bool(enrolled)}")
    try:
        save_guest_record(guest_id=guest_id, name=name)
    except OSError as exc:
        print(f"[RECEPTIONIST1] Could not save guest identity record: {exc}")

    interest = ask_and_confirm_preference(
        "What is your interest?", "interest", recorder, scribe, mouth
    )

    # Drinks: look at the table once on arrival, then turn to the guest once.
    receptionist_monitor.stop_gaze()
    mouth.speak("Please follow me to the drinks table.")
    observed = {}
    if drive(receptionist_monitor, "Navigate to drinks table", TABLE_POSE):
        try:
            observed = timed("Scan the drinks table", scan_drinks)
        except Exception as exc:
            print(f"[RECEPTIONIST1] Drink scan failed: {exc}")
    print(f"[RECEPTIONIST1] Drinks seen: {observed}")
    drive(receptionist_monitor, "Turn to guest at drinks table", TABLE_BACKWARD_POSE)
    receptionist_monitor.start_gaze(guest_id)
    mouth.speak("Please speak after you hear a sound.")
    drink = ask_and_confirm_preference(
        "What is your favorite drink?", "favorite drink", recorder, scribe, mouth
    )
    if drink:
        mouth.speak(drink_message(drink, observed))

    if enrolled and guest_number == 1:
        # Background VLM description, spoken to guest 2 later (bonus points).
        # Requested here, not at the door: the robot is facing the guest (good
        # crop) and listens to no one again until guest 2 is at the door, so the
        # CPU-heavy VLM cannot slow Whisper (1 Dec: 24 s transcription at the door).
        receptionist_monitor.request_guest_description(guest_id)

    if first_guest is not None:
        describe_first_guest(first_guest, mouth, receptionist_monitor)

    receptionist_monitor.stop_gaze()
    mouth.speak(
        "Please follow me to the living area and stay behind me while I’m moving. "
        "Please don’t stand in front of me until I ask you to."
    )
    drive(receptionist_monitor, "Navigate to seating area", SEATING_AREA_POSE)

    if host_registration is not None and not host_registration["enrolled"]:
        host_id = host_registration["guest_id"]
        if receptionist_monitor.face_and_enroll_host(host_id, timeout=35.0):
            host_registration["enrolled"] = True
            print(f"[RECEPTIONIST1] Faced and enrolled host identity as {host_id}")
        else:
            print("[RECEPTIONIST1] Host face/enrollment failed; continuing guest seating flow.")

    offer_seat(guest_number, guest_id, mouth, receptionist_monitor, enrolled=bool(enrolled))

    guest = {
        "guest_id": guest_id,
        "name": name,
        "interest": interest,
        "drink": drink,
        "enrolled": bool(enrolled),
    }
    try:
        save_guest_record(guest_id=guest_id, name=name, interest=interest, drink=drink)
        print(f"[RECEPTIONIST1] Saved {guest_id}: {guest['name']}")
    except OSError as exc:
        print(f"[RECEPTIONIST1] Could not save guest record: {exc}")
    return guest


def drink_message(drink, observed):
    """Sentence for where the favourite drink is, from the one-look table scan."""
    position = drink_position(observed, drink)
    where = {"left": "on the left side", "center": "in the center", "right": "on the right side"}
    if position:
        return f"Your favorite drink, {drink}, is {where.get(position, position)} of the table."
    if observed:
        phrases = {"left": "on the left", "center": "in the center", "right": "on the right"}
        labels = ", ".join(f"{label} {phrases[pos]}" for label, pos in sorted(observed.items()))
        return f"I could not find {drink}. I can see {labels} of the table."
    return f"I could not find {drink} on the table."


def describe_first_guest(first_guest, mouth, receptionist_monitor):
    """Tell guest 2 what guest 1 looks like (VLM, attributes it was sure about only)."""
    result = receptionist_monitor.guest_description(first_guest["guest_id"], timeout=3.0)
    sentence = appearance_sentence((result or {}).get("features") or {})
    if not sentence:
        print(f"[RECEPTIONIST1] No usable description of guest 1: {result}")
        return
    name = first_guest.get("name") or "our first guest"
    mouth.speak(f"Before we go, let me tell you about {name}, who is already here. {name} {sentence}")


def appearance_sentence(features):
    """Spoken attributes from VLM fields; anything 'unclear' is left out (wrong = -30)."""
    def clear(value):
        return value and value.strip().lower() not in ("unclear", "unknown", "none", "")
    parts = []
    shirt, pattern = features.get("shirt_color"), features.get("clothing_pattern")
    if clear(shirt) and clear(pattern):
        parts.append(f"is wearing a {shirt} {'graphic T-shirt' if pattern == 'graphic T' else pattern + ' shirt'}")
    elif clear(shirt):
        parts.append(f"is wearing a {shirt} shirt")
    if clear(features.get("hair_color")):
        parts.append(f"has {features['hair_color']} hair")
    glasses = (features.get("glasses") or "").lower()
    if glasses == "yes":
        parts.append("wears glasses")
    elif glasses == "no":
        parts.append("does not wear glasses")
    if not parts:
        return ""
    return (", ".join(parts[:-1]) + " and " + parts[-1] if len(parts) > 1 else parts[0]) + "."


def load_host():
    """Host details announced before the test: task_1/host.json (name/drink/interest)."""
    try:
        data = json.loads(HOST_FILE.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return {}
    return {key: (str(data.get(key) or "").strip() or None) for key in ("name", "drink", "interest")}


def shared_interest(a, b):
    """A word both interests share (e.g. 'football'), ignoring filler words."""
    if not a or not b:
        return None
    stop = {"and", "the", "a", "an", "to", "of", "in", "playing", "watching", "i", "like", "love"}
    words = lambda text: {w for w in re.findall(r"[a-z]+", text.lower()) if w not in stop and len(w) > 2}
    common = words(a) & words(b)
    return sorted(common)[0] if common else None


def guest_details(guest):
    name = guest.get("name") or "our guest"
    details = []
    if guest.get("drink"):
        details.append(f"likes {guest['drink']}")
    if guest.get("interest"):
        details.append(f"is interested in {guest['interest']}")
    return name, (f" {name} " + " and ".join(details) + ".") if details else ""


def introduce_guests(guests, mouth, receptionist_monitor):
    """Introduce the guests to each other, turning to each one being introduced."""
    receptionist_monitor.stop_gaze()
    host = load_host()
    if len(guests) == 2:
        pairs = ((guests[0], guests[1]), (guests[1], guests[0]))
    elif len(guests) == 1 and host.get("name"):
        pairs = (({"name": host["name"]}, guests[0]),)
    else:
        print(f"[RECEPTIONIST1] Not enough guests to introduce ({len(guests)})")
        return
    # Decide who is who among the seated people once, comparing them with each
    # other (robust to guests swapping seats and to small, side-on faces).
    enrolled_ids = [g["guest_id"] for g in guests if g.get("enrolled") and g.get("guest_id")]
    placement = {}
    if enrolled_ids:
        try:
            placement = timed("Match seated people to guests",
                              receptionist_monitor.match_people_to_guests, enrolled_ids, 2.0)
        except Exception as exc:
            print(f"[RECEPTIONIST1] Seated guest matching failed: {exc}")
            placement = {}
    for listener, introduced in pairs:
        if introduced.get("enrolled"):
            timed("Face the guest being introduced", receptionist_monitor.face_guest_once,
                  introduced["guest_id"], 6.0, track_id=placement.get(introduced["guest_id"]))
        name, details = guest_details(introduced)
        listener_name = listener.get("name") or "everyone"
        mouth.speak(f"{listener_name}, this is {name}.{details}")

    # Similarity bonus: a shared interest between guests and/or the host.
    people = [g for g in guests if g.get("interest")]
    if host.get("name") and host.get("interest"):
        people.append({"name": host["name"] + ", our host", "interest": host["interest"]})
    for i in range(len(people)):
        for j in range(i + 1, len(people)):
            common = shared_interest(people[i]["interest"], people[j]["interest"])
            if common:
                mouth.speak(f"{people[i]['name']} and {people[j]['name']} both enjoy {common}.")
                return


def seat_side(seat):
    """Describe a seat's position in the camera image as the robot sees it."""
    relative = int(seat.get("center_pixel_x", 320)) / max(1, int(seat.get("image_width", 640)))
    if relative < 1.0 / 3.0:
        return "on my left"
    if relative > 2.0 / 3.0:
        return "on my right"
    return "in front of me"


def offer_seat(guest_number, guest_id, mouth, receptionist_monitor, enrolled=True):
    """Find a free seat, turn to face it, and wait for the guest to sit.

    Never ends the task: a guest who cannot be shown a seat, or whose seating
    is not confirmed, is still introduced later (RoboCup scores per guest).
    Returns True when the guest was confirmed sitting.
    """
    # The guest may have walked in front of the robot and be hiding the chairs.
    if receptionist_monitor.guest_blocking_seats(guest_id):
        mouth.speak("Please stand behind me for a moment so I can see the seats.")
        time.sleep(3.0)

    seat = receptionist_monitor.get_available_seat(timeout=8.0)
    if seat is None:
        mouth.speak("Let me look around for a free seat.")
        seat = timed("Scan for a free seat", receptionist_monitor.scan_for_seat)

    if seat is None:
        print(f"[RECEPTIONIST1] Guest {guest_number}: no free seat found after scanning")
        mouth.speak("I cannot find a free seat. Please sit on any free seat you like.")
    else:
        print(f"[RECEPTIONIST1] Guest {guest_number}: offering free {seat.get('type', 'seat')} "
              f"{seat.get('id')} ({seat_side(seat)}); turning to face it")
        # Facing the seat is how the robot points at it.
        timed("Face the free seat", receptionist_monitor.face_seat, seat)
        # If the arm node is running, point with the arm too; speak only once
        # it reports pointing_done. Without an arm, behave exactly as before.
        arm = getattr(receptionist_monitor, "arm", None)
        pointed = False
        if arm is not None and arm.available():
            pointed, reason = timed("Arm points at the seat", arm.point_at_seat)
            print(f"[RECEPTIONIST1] Arm pointing: {pointed} ({reason})")
        mouth.speak("Please take the free seat in front of me.")
        if pointed:
            # Hold the gesture briefly, then bring the arm home before the
            # guest walks past it and before the robot turns or drives.
            time.sleep(ARM_POINT_HOLD_S)
            retract_arm(guest_number, receptionist_monitor)

    if not enrolled:
        # Without an identity "this guest sat down" can never be confirmed;
        # give them a moment instead of waiting 30 s for nothing.
        retract_arm(guest_number, receptionist_monitor)
        time.sleep(5.0)
        print(f"[RECEPTIONIST1] Guest {guest_number}: not enrolled; not waiting for seating confirmation")
        return False
    # Only move again once the guest is sitting AND the chair under them is
    # marked occupied; then turn to look at the seated guest.
    seated = receptionist_monitor.wait_for_guest_sitting(guest_id, None, timeout=20.0)
    if not seated:
        mouth.speak("Please have a seat on any free chair.")
        seated = receptionist_monitor.wait_for_guest_sitting(guest_id, None, timeout=10.0)
    # Safety net: the arm should already be home; retract does nothing if so.
    retract_arm(guest_number, receptionist_monitor)
    if not seated:
        print(f"[RECEPTIONIST1] Guest {guest_number}: seating not confirmed; continuing the task")
        return False
    print(f"[RECEPTIONIST1] Guest {guest_number}: seated on an occupied chair; turning to face them")
    timed("Face the seated guest", receptionist_monitor.face_guest_once, guest_id)
    return True


def retract_arm(guest_number, receptionist_monitor):
    """Bring the arm back home before the robot drives again (no-op without an arm)."""
    arm = getattr(receptionist_monitor, "arm", None)
    if arm is None or not arm.available():
        return
    done, reason = timed("Arm retract", arm.retract)
    print(f"[RECEPTIONIST1] Guest {guest_number}: arm retract {done} ({reason})")


def listen(mouth, recorder, label):
    """Chime to tell the guest it is their turn, then record their answer."""
    mouth.beep()
    return timed(label, recorder.record, "command.wav")


def ask_and_confirm_preference(question, label, recorder, scribe, mouth, max_attempts=3):
    """Ask a guest preference, repeat it for confirmation, and return it (None if never confirmed)."""
    for _ in range(max_attempts):
        recorder.calibrate()
        mouth.speak(question)
        filename = listen(mouth, recorder, f"Record {label}")
        if not filename:
            mouth.speak("I didn't hear you. " + question)
            continue

        try:
            _face("normal")  # FACE: recording ended, transcribing -> loading
            answer = timed(f"Transcribe {label}", scribe.listen, filename)
            _face("smile")  # FACE: transcript ready
            answer = answer.strip().strip(" \t\r\n.,!?;:")
            answer = normalize_preference_answer(answer)
            print(f"[RECEPTIONIST1] Heard {label}: {answer!r}")  # LOG (2 Dec)
        except Exception as exc:
            _face("smile")  # FACE: transcription error, back to smiling before the retry
            print(f"[RECEPTIONIST1] Could not transcribe {label}: {exc}")
            mouth.speak("Sorry, could you repeat that?")
            continue
        finally:
            if os.path.exists(filename):
                os.remove(filename)

        if not answer:
            mouth.speak("I didn't catch that. " + question)
            continue

        for _ in range(3):
            recorder.calibrate()
            spoken_label = "favorite drink" if label == "drink" else label
            mouth.speak(f"I heard your {spoken_label} is {answer}. Is that right?")
            filename = listen(mouth, recorder, f"Record {label} confirmation")
            if not filename:
                mouth.speak("Please answer yes or no.")
                continue

            try:
                _face("normal")  # FACE: recording ended, transcribing -> loading
                confirmation = timed(
                    f"Transcribe {label} confirmation", scribe.listen, filename
                )
                _face("smile")  # FACE: transcript ready
            except Exception as exc:
                _face("smile")  # FACE: transcription error, back to smiling before the retry
                print(f"[RECEPTIONIST1] Could not transcribe confirmation: {exc}")
                mouth.speak("Sorry, please answer yes or no.")
                continue
            finally:
                if os.path.exists(filename):
                    os.remove(filename)

            decision = Receptionist1._yes_no(confirmation)
            print(f"[RECEPTIONIST1] Heard {label} confirmation: {confirmation!r} -> {decision}")  # LOG (2 Dec)
            if decision == "yes":
                return answer
            if decision == "no":
                break
            mouth.speak("Please answer yes or no.")
    print(f"[RECEPTIONIST1] {label} not confirmed after {max_attempts} attempts")
    return None


def normalize_preference_answer(answer):
    """Remove common first-person framing while keeping the actual preference."""
    framing = re.compile(
        r"^(?:my interest is|my favorite drink is|i am interested in|"
        r"i'm interested in|i like to|i like|i enjoy|i love)\s+",
        re.IGNORECASE,
    )
    return framing.sub("", answer, count=1).strip(" \t\r\n.,!?;:")


def next_guest_id():
    """Allocate a stable logical identity without reusing a stored guest ID."""
    try:
        records = json.loads(GUEST_RECORDS_FILE.read_text(encoding="utf-8"))
        numbers = [
            int(item["guest_id"].split("_")[-1])
            for item in records
            if isinstance(item, dict)
            and str(item.get("guest_id", "")).startswith("guest_")
            and str(item["guest_id"]).split("_")[-1].isdigit()
        ]
    except (OSError, json.JSONDecodeError, TypeError):
        numbers = []
    return f"guest_{max(numbers, default=0) + 1}"


def save_guest_record(guest_id, name, interest=None, drink=None):
    """Persist confirmed guest details under the next guest_N identifier."""
    try:
        records = json.loads(GUEST_RECORDS_FILE.read_text(encoding="utf-8"))
        if not isinstance(records, list):
            records = []
    except (OSError, json.JSONDecodeError):
        records = []

    existing = next(
        (item for item in records if isinstance(item, dict) and item.get("guest_id") == guest_id),
        None,
    )
    if existing is None:
        existing = {
            "guest_id": guest_id,
            "captured_at": datetime.now().astimezone().isoformat(timespec="seconds"),
        }
        records.append(existing)
    existing.update({
        "name": name,
        "interest": interest if interest is not None else existing.get("interest"),
        "favorite_drink": drink if drink is not None else existing.get("favorite_drink"),
    })
    GUEST_RECORDS_FILE.parent.mkdir(parents=True, exist_ok=True)
    GUEST_RECORDS_FILE.write_text(
        json.dumps(records, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )
    return guest_id


def is_receptionist1_trigger(user_text):
    """Recognize explicit task requests and common Whisper variations."""
    normalized = " ".join(user_text.lower().split())
    trigger_phrases = (
        "start receptionist1",
        "start receptionist one",
        "start receptionist task",
        "start reception task",
        "start task 1",
        "start task one",
        "start the task",
        "start task",
        "start the toss",  # Common transcription of "start the task".
    )
    return any(phrase in normalized for phrase in trigger_phrases)


def is_vision_question(user_text):
    """Recognize spoken requests for a concise description of the camera view."""
    normalized = " ".join(user_text.lower().strip(" .,!?").split())
    phrases = (
        "what do you see",
        "what can you see",
        "describe what you see",
        "describe the scene",
        "tell me what you see",
        "what is in front of you",
        "look around and describe",
    )
    return any(phrase in normalized for phrase in phrases)


def speak_receptionist_reply(mouth, reply):
    """Speak the complete reply in one Piper request to avoid model reloads."""
    spelling_pattern = re.compile(
        r"(?<![A-Za-z])(?:[A-Za-z](?:-[A-Za-z]){1,})"
        r"(?:\s+[A-Za-z](?:-[A-Za-z]){1,})*(?![A-Za-z])"
    )
    segments = []
    cursor = 0

    for match in spelling_pattern.finditer(reply):
        normal_speed_text = reply[cursor:match.start()]
        if normal_speed_text.strip():
            segments.append((normal_speed_text.strip(), 1.0))

        # Keep trailing punctuation with the spelling for natural intonation.
        end = match.end()
        while end < len(reply) and reply[end] in ".,?!:;":
            end += 1
        letters = match.group().replace("-", ", ") + reply[match.end():end]
        segments.append((letters.strip(), 1.6))
        cursor = end

    remaining = reply[cursor:]
    if remaining.strip():
        segments.append((remaining.strip(), 1.0))

    if segments:
        mouth.speak(" ".join(text for text, _ in segments))


def normalize_spelling_for_speech(reply):
    """Spell the model's proposed name explicitly in the confirmation question."""
    match = re.search(r"(?i)\bspelled\s+([^?.!]+)", reply)
    if not match:
        return reply

    target = match.group(1).strip()
    # The model may already have emitted letter-by-letter spelling.
    if re.search(r"\b[A-Za-z](?:-[A-Za-z]){1,}\b", target):
        return reply

    words = re.findall(r"[A-Za-z]+", target)
    if not words:
        return reply

    if all(len(word) == 1 for word in words):
        spelled = "-".join(word.upper() for word in words)
    else:
        spelled = " ".join("-".join(letter.upper() for letter in word) for word in words)

    start, end = match.span(1)
    raw_target = reply[start:end]
    leading_spaces = len(raw_target) - len(raw_target.lstrip())
    trailing_spaces = len(raw_target) - len(raw_target.rstrip())
    return (
        reply[:start]
        + raw_target[:leading_spaces]
        + spelled
        + (raw_target[-trailing_spaces:] if trailing_spaces else "")
        + reply[end:]
    )

if __name__ == "__main__":
    main()
