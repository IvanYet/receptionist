"""Speech-only run of the receptionist guest dialogue (no navigation, no camera).

Uses the real Mouth (Piper + chime), Recorder (VAD), Scribe (Whisper),
Receptionist1 name confirmation and the task's interest/drink questions.

    .robot-venv/bin/python -m robo_cup_robot.task_manager.test_speech_dialogue [--llm]

--llm turns on the Ollama fallback for unclear name answers
(RECEPTIONIST1_LLM_FALLBACK is False in speech_config.py on the robot).
"""

import argparse
import os

from robo_cup_robot.speech import speech_config
from robo_cup_robot.speech.mouth import Mouth
from robo_cup_robot.speech.recorder import Recorder
from robo_cup_robot.speech.whisper import Scribe
from robo_cup_robot.task_1.receptionist1 import Receptionist1
from robo_cup_robot.task_manager.main import (
    ask_and_confirm_preference, listen, normalize_spelling_for_speech,
    speak_receptionist_reply, timed,
)


def ask_name(recorder, scribe, mouth):
    """Same loop as welcome_and_escort_guest, without the camera enrollment."""
    task = Receptionist1()
    recorder.calibrate()
    mouth.speak(task.start())
    while not task.complete:
        filename = listen(mouth, recorder, "Record receptionist response")
        if not filename:
            recorder.calibrate()
            mouth.speak("I didn't hear you. What is your name?")
            continue
        try:
            text = timed("Transcribe", scribe.listen, filename)
            print(f"[GUEST]: {text}")
            reply = task.respond(text)
            if reply:
                reply = normalize_spelling_for_speech(reply)
                print(f"[ROBOT]: {reply}")
                if not task.complete:
                    recorder.calibrate()
                speak_receptionist_reply(mouth, reply)
        finally:
            if os.path.exists(filename):
                os.remove(filename)
    return task.confirmed_name


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--llm", action="store_true", help="enable the Ollama name fallback")
    args = parser.parse_args()
    speech_config.RECEPTIONIST1_LLM_FALLBACK = args.llm
    print(f"LLM name fallback: {'ON (' + speech_config.OLLAMA_MODEL + ')' if args.llm else 'OFF'}")

    mouth, recorder, scribe = Mouth(), Recorder(), Scribe()
    name = ask_name(recorder, scribe, mouth)
    mouth.speak("Please speak after you hear a sound.")
    interest = ask_and_confirm_preference("What is your interest?", "interest", recorder, scribe, mouth)
    drink = ask_and_confirm_preference("What is your favorite drink?", "favorite drink", recorder, scribe, mouth)
    summary = f"Thank you. Your name is {name}, you like {drink}, and you are interested in {interest}."
    print(f"\n[RESULT] name={name!r} interest={interest!r} drink={drink!r}")
    mouth.speak(summary)
    mouth.close()


if __name__ == "__main__":
    main()
