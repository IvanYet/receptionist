"""YuNet face detection + SFace embeddings, matching the Help Me Carry enrollment."""

from pathlib import Path

import cv2
import numpy as np

MODELS = Path(__file__).resolve().parent / "models"
# Help Me Carry used 40 px; on this low-mounted RealSense a standing guest's
# face is only ~38 px at 2-2.5 m, so accept slightly smaller faces.
MIN_FACE_PX = 30


class FaceEncoder:
    def __init__(self, detector_path=MODELS / "face_detection_yunet_2023mar.onnx",
                 recognizer_path=MODELS / "face_recognition_sface_2021dec.onnx"):
        self.detector = cv2.FaceDetectorYN_create(str(detector_path), "", (640, 480), 0.85, 0.3, 5000)
        self.recognizer = cv2.FaceRecognizerSF_create(str(recognizer_path), "")

    def faces_for_people(self, frame, boxes):
        """Return one unit face embedding (or None) per person box.

        A face is assigned to the smallest person box containing its center, so a
        nearer person's box overlapping a farther one does not steal its face.
        """
        result = [None] * len(boxes)
        if not boxes:
            return result
        h, w = frame.shape[:2]
        self.detector.setInputSize((w, h))
        _, faces = self.detector.detect(frame)
        if faces is None:
            return result
        for row in faces:
            fx, fy, fw, fh = row[:4]
            if min(fw, fh) < MIN_FACE_PX:
                continue
            cx, cy = fx + fw / 2, fy + fh / 2
            contained = [((x2 - x1) * (y2 - y1), i) for i, (x1, y1, x2, y2) in enumerate(boxes)
                         if x1 <= cx <= x2 and y1 <= cy <= y2]
            if not contained:
                continue
            _, index = min(contained)
            try:
                aligned = self.recognizer.alignCrop(frame, row.reshape(1, -1))
                vector = np.asarray(self.recognizer.feature(aligned), np.float32).reshape(-1)
            except cv2.error:
                continue
            norm = float(np.linalg.norm(vector))
            if np.isfinite(vector).all() and norm > 1e-8:
                result[index] = vector / norm
        return result
