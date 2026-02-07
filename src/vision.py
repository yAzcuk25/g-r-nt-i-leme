from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable, List, Optional, Sequence, Set

import cv2

try:
    from ultralytics import YOLO
except Exception as exc:  # model import hataları çalışmada kullanıcıya net görülsün
    YOLO = None
    _IMPORT_ERROR = exc
else:
    _IMPORT_ERROR = None


@dataclass
class Detection:
    cls_name: str
    confidence: float
    x_center_norm: float
    y_center_norm: float
    width_norm: float
    height_norm: float


class ObstacleDetector:
    def __init__(
        self,
        model_path: str,
        obstacle_classes: Iterable[str],
        confidence_threshold: float = 0.4,
    ) -> None:
        if YOLO is None:
            raise RuntimeError(
                "ultralytics import edilemedi. `pip install -r requirements.txt` çalıştırın."
            ) from _IMPORT_ERROR

        self.model = YOLO(model_path)
        self.obstacle_classes: Set[str] = {name.lower() for name in obstacle_classes}
        self.confidence_threshold = confidence_threshold

    def detect_obstacles(self, frame) -> List[Detection]:
        """Frame üzerinde tespit yapar ve sadece engel sınıflarını döndürür."""
        detections: List[Detection] = []

        results = self.model.predict(frame, verbose=False)
        if not results:
            return detections

        result = results[0]
        names = result.names

        if result.boxes is None:
            return detections

        h, w = frame.shape[:2]
        for box in result.boxes:
            conf = float(box.conf.item())
            if conf < self.confidence_threshold:
                continue

            cls_idx = int(box.cls.item())
            cls_name = str(names[cls_idx]).lower()
            if cls_name not in self.obstacle_classes:
                continue

            x1, y1, x2, y2 = box.xyxy[0].tolist()
            x_center = ((x1 + x2) / 2.0) / w
            y_center = ((y1 + y2) / 2.0) / h
            width = (x2 - x1) / w
            height = (y2 - y1) / h

            detections.append(
                Detection(
                    cls_name=cls_name,
                    confidence=conf,
                    x_center_norm=x_center,
                    y_center_norm=y_center,
                    width_norm=width,
                    height_norm=height,
                )
            )

        return detections


class CameraStream:
    def __init__(self, camera_index: int | str = 0) -> None:
        self.cap = cv2.VideoCapture(camera_index)
        if not self.cap.isOpened():
            raise RuntimeError(f"Kamera açılamadı: {camera_index}")

    def read(self):
        ok, frame = self.cap.read()
        if not ok:
            return None
        return frame

    def release(self) -> None:
        self.cap.release()


def choose_avoid_direction(detections: Sequence[Detection]) -> int:
    """
    Engel görüntünün solundaysa sağa(+1), sağındaysa sola(-1) kaç.
    """
    if not detections:
        return 1

    dominant = max(detections, key=lambda d: d.width_norm * d.height_norm)
    return -1 if dominant.x_center_norm > 0.5 else 1
