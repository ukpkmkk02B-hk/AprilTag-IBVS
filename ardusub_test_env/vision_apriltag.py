import math
import time
from dataclasses import dataclass
from typing import Iterable, List, Optional, Sequence, Tuple


Point2D = Tuple[float, float]


@dataclass(frozen=True)
class TagMeasurement:
    timestamp: float
    tag_id: int
    center_u: float
    center_v: float
    corners: List[Point2D]
    area_px: float
    angle_rad: float
    decision_margin: float = 0.0


def _as_point(point: Sequence[float]) -> Point2D:
    return float(point[0]), float(point[1])


def polygon_area(points: Iterable[Point2D]) -> float:
    pts = list(points)
    if len(pts) < 3:
        return 0.0

    area = 0.0
    for i, (x1, y1) in enumerate(pts):
        x2, y2 = pts[(i + 1) % len(pts)]
        area += x1 * y2 - x2 * y1
    return abs(area) * 0.5


def tag_angle_from_corners(corners: Sequence[Point2D]) -> float:
    if len(corners) < 2:
        return 0.0
    x0, y0 = corners[0]
    x1, y1 = corners[1]
    return math.atan2(y1 - y0, x1 - x0)


def corners_to_measurement(tag_id: int, corners: Sequence[Sequence[float]],
                           timestamp: Optional[float] = None,
                           decision_margin: float = 0.0) -> TagMeasurement:
    pts = [_as_point(point) for point in corners]
    if not pts:
        raise ValueError("corners must contain at least one point")

    center_u = sum(point[0] for point in pts) / len(pts)
    center_v = sum(point[1] for point in pts) / len(pts)
    return TagMeasurement(
        timestamp=time.time() if timestamp is None else float(timestamp),
        tag_id=int(tag_id),
        center_u=center_u,
        center_v=center_v,
        corners=pts,
        area_px=polygon_area(pts),
        angle_rad=tag_angle_from_corners(pts),
        decision_margin=float(decision_margin),
    )


def detection_to_measurement(detection, timestamp: Optional[float] = None) -> TagMeasurement:
    tag_id = getattr(detection, "tag_id")
    corners = getattr(detection, "corners")
    decision_margin = getattr(detection, "decision_margin", 0.0)
    return corners_to_measurement(
        tag_id=tag_id,
        corners=corners,
        timestamp=timestamp,
        decision_margin=decision_margin,
    )


class AprilTagCamera:
    """Live camera AprilTag detector. Imports vision dependencies lazily."""

    def __init__(self, camera_index: int = 0, tag_family: str = "tag36h11"):
        try:
            import cv2
            from pupil_apriltags import Detector
        except ImportError as exc:
            raise RuntimeError(
                "AprilTagCamera requires opencv-python and pupil-apriltags"
            ) from exc

        self.cv2 = cv2
        self.capture = cv2.VideoCapture(camera_index)
        if not self.capture.isOpened():
            raise RuntimeError(f"Unable to open camera index {camera_index}")

        self.detector = Detector(families=tag_family)

    def read(self, target_tag_id: Optional[int] = None):
        ok, frame = self.capture.read()
        if not ok:
            raise RuntimeError("camera frame read failed")

        gray = self.cv2.cvtColor(frame, self.cv2.COLOR_BGR2GRAY)
        detections = self.detector.detect(gray)
        if target_tag_id is not None:
            detections = [
                detection for detection in detections
                if getattr(detection, "tag_id") == target_tag_id
            ]

        if not detections:
            return frame, None

        best = max(detections, key=lambda item: getattr(item, "decision_margin", 0.0))
        return frame, detection_to_measurement(best)

    def release(self):
        self.capture.release()
