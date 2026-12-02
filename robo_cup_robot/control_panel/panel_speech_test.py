"""Speech-only test for the control panel: the task's own Mouth / Recorder (with the
loudness gate) / Scribe, per-question hints, keyword extraction and drink snapping.
No driving. Every recording is kept in the folder given as argv[1] for playback.
"""
import re
import sys
import time
from pathlib import Path

from robo_cup_robot.speech.mouth import Mouth
from robo_cup_robot.speech.recorder import Recorder
from robo_cup_robot.speech.speech_config import SCRIBE_HINTS
from robo_cup_robot.speech.whisper import Scribe
from robo_cup_robot.task_1.receptionist1 import Receptionist1
from robo_cup_robot.task_manager.main import normalize_preference_answer, snap_to_known_drink

PROMPTS = [
    ("name", "Hello, what is your name?"),
    ("yes/no", "Please answer yes or no. Is it sunny today?"),
    ("interest", "What is your interest? Please answer in a sentence, like: my interest is football."),
    ("yes/no", "Say no."),
    ("favorite drink", "What is your favorite drink? Please answer in a sentence, like: my favorite drink is coffee."),
    ("yes/no", "Please answer yes or no."),
    ("silence", "Now stay quiet, do not say anything."),
]


def main(folder):
    folder.mkdir(parents=True, exist_ok=True)
    mouth, scribe, recorder = Mouth(), Scribe(), Recorder()
    results = []
    for number, (kind, prompt) in enumerate(PROMPTS, 1):
        print(f"\n===== {number}/{len(PROMPTS)} [{kind}] robot: {prompt}", flush=True)
        recorder.calibrate()
        mouth.speak(prompt)
        mouth.beep()
        path = folder / f"{time.strftime('%H%M%S')}_test{number}_{re.sub(r'[^a-z]+', '-', kind)}.wav"
        filename = recorder.record(str(path))
        if not filename:
            print(">>> nothing heard (gate / no speech): the task would ask again", flush=True)
            results.append((kind, "(nothing heard)", ""))
            mouth.speak("I did not hear you.")
            continue
        started = time.perf_counter()
        text = scribe.listen(filename, hint=SCRIBE_HINTS.get(kind, SCRIBE_HINTS["yes/no"]))
        seconds = time.perf_counter() - started
        if kind == "yes/no":
            extra = f"yes/no: {Receptionist1._yes_no(text)}"
        elif kind == "name":
            extra = f"robot keeps: {Receptionist1._extract_name(text)!r}"
        elif kind in ("interest", "favorite drink"):
            answer = normalize_preference_answer(text.strip().strip(" .,!?;:"))
            if kind == "favorite drink":
                answer = snap_to_known_drink(answer)
            extra = f"robot keeps: {answer!r}"
        else:
            extra = "(should have been 'nothing heard')"
        print(f">>> HEARD: {text!r}   ({seconds:.2f}s)   {extra}   [recording {path.name}]", flush=True)
        results.append((kind, text, extra))
        mouth.speak(f"I heard: {text}" if text else "I did not catch that.")
    print("\n===== SUMMARY =====", flush=True)
    for kind, text, extra in results:
        print(f"  {kind:15s} {text!r:45s} {extra}", flush=True)
    mouth.speak("Speech test finished.")


if __name__ == "__main__":
    try:
        main(Path(sys.argv[1]) if len(sys.argv) > 1 else Path("recordings"))
    except KeyboardInterrupt:
        print("\nStopped.", flush=True)
