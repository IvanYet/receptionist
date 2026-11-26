"""Preview "you can talk now" sounds after the robot's prompt.

Plays the prompt with the robot's Piper voice, then each candidate sound, so
you can pick one. Run from the receptionist folder:
    .robot-venv/bin/python -m robo_cup_robot.speech.test_beep
"""

import time

import numpy as np

from robo_cup_robot.speech.mouth import Mouth


def tone(rate, notes, volume=0.35):
    """Concatenate (frequency_hz, seconds) notes with soft fades; returns int16 PCM bytes."""
    parts = []
    for frequency, seconds in notes:
        t = np.arange(int(rate * seconds)) / rate
        wave = np.sin(2 * np.pi * frequency * t) + 0.25 * np.sin(4 * np.pi * frequency * t)
        fade = min(len(t) // 4, int(rate * 0.015))
        envelope = np.ones_like(t)
        envelope[:fade] = np.linspace(0, 1, fade)
        envelope[-fade:] = np.linspace(1, 0, fade)
        parts.append(wave * envelope)
    audio = np.concatenate(parts)
    audio = audio / np.max(np.abs(audio)) * volume
    return (audio * 32767).astype(np.int16).tobytes()


OPTIONS = {
    "1 - single beep": [(880, 0.18)],
    "2 - rising two-tone chime": [(660, 0.12), (990, 0.18)],
    "3 - double beep": [(1000, 0.09), (0, 0.06), (1000, 0.09)],
}


def main():
    mouth = Mouth()
    stream = mouth._output_stream()
    for label, notes in OPTIONS.items():
        print(f"\n[OPTION {label}]")
        mouth.speak(f"Option {label.split(' ')[0]}.")
        time.sleep(0.4)
        mouth.speak("Please speak after you hear a sound. What is your name?")
        time.sleep(0.15)
        stream.write(tone(mouth.rate, notes))
        time.sleep(1.5)
    mouth.close()


if __name__ == "__main__":
    main()
