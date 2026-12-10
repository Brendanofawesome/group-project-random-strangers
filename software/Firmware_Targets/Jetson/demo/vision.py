"""Camera adapter, data passed between threads, and latest-frame preview rendering."""
from __future__ import annotations

from dataclasses import dataclass
from io import BytesIO
import math
from pathlib import Path
from time import monotonic
from typing import Protocol

import numpy as np
from PIL import Image, ImageDraw, ImageFont


Vec3 = tuple[float, float, float]
BALL = 1
PERSON = 0
COLORS = ("#65f0be", "#65c8ff", "#ffc77b", "#ecc0ff")
TRAJECTORY_COLOR = "#ffd584"

def _hex_to_bgr(hex_color: str) -> tuple[int, int, int]:
    """Converts a '#RRGGBB' hex string to an OpenCV (B, G, R) tuple."""
    
    h = hex_color.lstrip("#")
    r, g, b = int(h[0:2], 16), int(h[2:4], 16), int(h[4:6], 16)
    return (b, g, r)

@dataclass(frozen=True, slots=True)
class Intrinsics:
    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int

    def project(self, point: Vec3) -> tuple[float, float] | None:
        x, y, z = point
        if z >= -.05:
            return None
        return self.cx + self.fx * x / -z, self.cy - self.fy * y / -z


@dataclass(frozen=True, slots=True)
class Pose:
    rotation: np.ndarray
    translation: np.ndarray

    def world(self, point: Vec3) -> Vec3:
        return tuple(self.rotation @ point + self.translation)

    def camera(self, point: Vec3) -> Vec3:
        return tuple(self.rotation.T @ (np.asarray(point) - self.translation))


@dataclass(frozen=True, slots=True)
class Detection:
    id: int
    label: int
    confidence: float
    camera: Vec3 | None
    box: tuple[float, float, float, float] | None


@dataclass(frozen=True, slots=True)
class Frame:
    time: float
    received: float
    source: int
    intrinsics: Intrinsics
    pose: Pose | None
    detections: tuple[Detection, ...]
    image: np.ndarray | Image.Image | None
    detection_ready: bool = True
    camera_fps: float | None = None


class Camera(Protocol):
    def grab(self, preview: bool, source: int) -> Frame | None: ...
    def close(self) -> None: ...


def finite_point(values) -> Vec3 | None:
    values = tuple(float(value) for value in values)
    if len(values) != 3 or not all(math.isfinite(value) for value in values):
        return None
    return values


def quaternion_matrix(orientation) -> np.ndarray | None:
    q = np.asarray(orientation, dtype=float)
    norm = float(np.linalg.norm(q))
    if not math.isfinite(norm) or norm < 1e-9:
        return None
    x, y, z, w = q / norm
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
        [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)],
    ])


class ZedCamera:
    def __init__(self, model: Path, confidence: float, fps: int):
        from ..software_predictor.ZedHandler import ZedHandler

        self.camera = ZedHandler(
            model, confidence_percent=confidence, static_camera=True, include_people=True,
            camera_coordinates=True, camera_fps=fps, measure_framerate=True,
        )
        try:
            info = self.camera.get_camera_intrinsics()
            self.intrinsics = Intrinsics(info.fx, info.fy, info.cx, info.cy, info.width, info.height)
        except Exception:
            self.camera.close()
            raise
        self._first_image: int | None = None
        self._last_objects: int | None = None

    def grab(self, preview: bool, source: int) -> Frame | None:
        if not self.camera.grab():
            return None
        
        received = monotonic()
        image_time = self.camera.image_timestamp_ns
        if self._first_image is None or image_time < self._first_image:
            self._first_image = image_time
            self._last_objects = None
            
        objects, _ = self.camera.get_objects()
        object_time = self.camera.object_timestamp_ns or image_time
        matched = self.camera.objects_are_new and object_time == image_time and object_time != self._last_objects
        detections = []
        if matched:
            self._last_objects = object_time
            boxes = {}
            
            for item in self.camera.get_boxes():
                points = np.asarray(item.bounding_box_2d, dtype=float)
                if points.shape == (4, 2) and np.isfinite(points).all():
                    boxes[(item.raw_label, item.object_id)] = (*map(float, points.min(axis=0)), *map(float, points.max(axis=0)))
            for item in objects:
                state = getattr(item.tracking_state, "name", str(item.tracking_state))
                if state in ("SEARCHING", "TERMINATE") or not math.isfinite(item.confidence):
                    continue
                center = finite_point(item.position)
                if center is not None and center[2] >= -.05:
                    center = None
                detections.append(Detection(item.object_id, item.raw_label, item.confidence, center,
                                            boxes.get((item.raw_label, item.object_id))))

        pose = None
        measured_pose = self.camera.get_camera_pose()
        if measured_pose is not None and image_time - self._first_image >= 1_500_000_000:
            pose_time = measured_pose.timestamp_ns or image_time
            rotation = quaternion_matrix(measured_pose.orientation)
            origin = finite_point(measured_pose.position)
            if abs(pose_time - image_time) <= 20_000_000 and rotation is not None and origin is not None:
                pose = Pose(rotation, np.asarray(origin))
        
        pixels = np.asarray(self.camera.get_image()).copy() if preview else None
        return Frame(image_time * 1e-9, received, source, self.intrinsics, pose,
                     tuple(detections), pixels, matched, self.camera.application_fps)

    def close(self) -> None:
        self.camera.close()


def encode_preview(frame: Frame, target_id: int | None,
                   paths: dict[int, list[Vec3]]) -> bytes:
    if isinstance(frame.image, Image.Image):
        image = frame.image
    else:
        pixels = np.ascontiguousarray(frame.image)
        height, width = pixels.shape[:2]
        image = Image.frombytes("RGB", (width, height), pixels.tobytes(), "raw", "BGRX")
    
    draw = ImageDraw.Draw(image)
    font = ImageFont.load_default()
    
    for obj in frame.detections:
        if obj.label != BALL or obj.box is None:
            continue #wat
        
        color = "#fff1ab" if obj.id == target_id else COLORS[obj.id % len(COLORS)]
        
        left, top, right, bottom = obj.box
        draw.rectangle((left, top, right, bottom), outline=color, width=2)
        label = "Ball" if obj.id < 0 else f"Ball {obj.id}"
        if obj.id == target_id:
            label += "  TARGET"
            
        label_x, label_y = max(1, left), max(1, top - 16)
        length = draw.textlength(label, font=font)
        draw.rounded_rectangle((label_x, label_y, label_x + length + 8, label_y + 14), radius=3, fill="#0c171d")
        draw.text((label_x + 4, label_y + 1), label, font=font, fill=color)
    
    if frame.pose is not None:
        for ball_id, path in paths.items():
            if not any(item.id == ball_id and item.label == BALL for item in frame.detections):
                continue
            pixels = [frame.intrinsics.project(frame.pose.camera(point)) for point in path]
            for first, second in zip(pixels[::2], pixels[1::2]):
                if first is not None and second is not None and all(abs(value) < 100_000 for value in (*first, *second)):
                    draw.line((first, second), fill=TRAJECTORY_COLOR, width=2)
                    
    buffer = BytesIO()
    image.save(buffer, format="JPEG", quality=78)
    return buffer.getvalue()
