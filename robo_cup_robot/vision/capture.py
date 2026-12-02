"""Save annotated YOLO frames during a task run (1 Dec, optional, off by default).

Enabled only when RECEPTIONIST_CAPTURE_DIR is set. The vision node saves its
accepted (verified, tracked) person and chair boxes whenever what it accepts
changes - a guest gets identified, a seat turns occupied, a person sits down -
at most once per ``min_interval`` seconds. Distances in the labels are ignored
when deciding whether something changed, so standing still does not flood the
folder. The task process saves one frame per drink scan (drink_finder).
"""

import os
import re
import time
from pathlib import Path

import cv2


def capture_dir():
    """The capture folder from RECEPTIONIST_CAPTURE_DIR, created on demand, or None."""
    path = os.environ.get("RECEPTIONIST_CAPTURE_DIR", "").strip()
    if not path:
        return None
    folder = Path(path).expanduser()
    folder.mkdir(parents=True, exist_ok=True)
    return folder


def _slug(text, limit=80):
    return re.sub(r"[^A-Za-z0-9_.-]+", "_", text).strip("_")[:limit]


def save_frame(folder, frame, name):
    """Write ``frame`` as <time>_<name>.jpg in ``folder``; returns the path or None."""
    if folder is None or frame is None:
        return None
    stamp = time.strftime("%H%M%S") + f"_{int(time.time() * 1000) % 1000:03d}"
    path = Path(folder) / f"{stamp}_{_slug(name)}.jpg"
    try:
        cv2.imwrite(str(path), frame)
        return path
    except Exception:
        return None


def _label_key(label):
    """'guest_6 (sitting, head 1.1m, 2.3m)' -> 'guest_6 sitting'; 'chair: occupied seat (2.0m)' -> as is."""
    head, _, rest = str(label).partition(" (")
    first = rest.split(",")[0].rstrip(")").strip()
    if first and not re.match(r"^[\d.>]+m$", first):
        return f"{head} {first}"
    return head


class AcceptedCapture:
    """Save the annotated frame when the set of accepted detections changes."""

    def __init__(self, folder, min_interval=1.0):
        self.folder = folder
        self.min_interval = float(min_interval)
        self.last_keys = None
        self.last_saved = 0.0
        self.count = 0

    def maybe_save(self, annotated_frame, boxes):
        """boxes: {box_id: {"label": ...}} as drawn on ``annotated_frame``."""
        if self.folder is None or annotated_frame is None or not boxes:
            return None
        keys = sorted(_label_key(info.get("label", "")) for info in boxes.values())
        now = time.monotonic()
        if keys == self.last_keys or now - self.last_saved < self.min_interval:
            return None
        self.last_keys, self.last_saved = keys, now
        self.count += 1
        return save_frame(self.folder, annotated_frame, "vision_" + "+".join(keys))
