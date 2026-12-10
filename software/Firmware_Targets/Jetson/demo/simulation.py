"""Deterministic fixed-camera scene and a byte-level mock of both controllers."""
from __future__ import annotations

from dataclasses import dataclass, field
import math
from struct import pack, unpack
from threading import Lock
from time import monotonic

import numpy as np
from PIL import Image, ImageDraw

from .config import PITCH_MAX, Settings, YAW_PERIOD
from .vision import BALL, PERSON, Detection, Frame, Intrinsics, Pose


@dataclass
class SimulationState:
    lock: Lock = field(default_factory=Lock)
    offline: set[str] = field(default_factory=set)
    timeout_next: set[str] = field(default_factory=set)
    hide_balls: bool = False

    def set_fault(self, fault: str) -> None:
        with self.lock:
            if fault == "restore":
                self.offline.clear()
                self.timeout_next.clear()
                self.hide_balls = False
            elif fault == "lost-target":
                self.hide_balls = not self.hide_balls
            elif fault in ("pitch-offline", "yaw-offline"):
                name = fault.split("-")[0]
                self.offline.symmetric_difference_update({name})
            elif fault in ("pitch-timeout", "yaw-timeout"):
                self.timeout_next.add(fault.split("-")[0])
            else:
                raise ValueError("Unknown simulation fault")


class SimulatedBus:
    def __init__(self, settings: Settings, faults: SimulationState):
        self.axes = {settings.yaw_address: "yaw", settings.pitch_address: "pitch"}
        self.faults = faults
        self.angle = dict.fromkeys(self.axes.values(), 0.0)
        self.target = self.angle.copy()
        self.previous = monotonic()
        self.closed = False

    def transfer(self, address: int, payload: bytes, read_count: int) -> bytes:
        if self.closed:
            raise OSError("Simulated bus is closed")
        axis = self.axes[address]
        with self.faults.lock:
            if axis in self.faults.offline:
                raise OSError(f"Simulated {axis} controller disconnected")
            timed_out = axis in self.faults.timeout_next
            self.faults.timeout_next.discard(axis)

        now = monotonic()
        travel = 8.0 * (now - self.previous)
        self.previous = now
        for name, target in self.target.items():
            delta = target - self.angle[name]
            if name == "yaw":
                delta = (delta + math.pi) % math.tau - math.pi
            self.angle[name] += max(-travel, min(travel, delta))
            if name == "yaw":
                self.angle[name] %= YAW_PERIOD

        register = payload[0]
        if register == 0 and read_count == 1:
            response = b"\x01"
        elif register == 1 and read_count == 4:
            response = pack("<f", self.angle[axis])
        elif register == 2 and read_count == 4:
            response = pack("<f", self.target[axis])
        elif register == 2 and len(payload) == 5:
            value = unpack("<f", payload[1:])[0]
            self.target[axis] = value % YAW_PERIOD if axis == "yaw" else min(max(0, value), PITCH_MAX)
            response = b""
        else:
            raise OSError("Invalid simulated register request")
        if timed_out:
            raise TimeoutError(f"Simulated {axis} I2C timeout")
        return response

    def close(self) -> None:
        self.closed = True


class SimulatedCamera:
    def __init__(self, faults: SimulationState):
        self.faults = faults
        self.intrinsics = Intrinsics(470, 470, 400, 225, 800, 450)
        self.pose = Pose(np.eye(3), np.zeros(3))
        self.start = monotonic()
        self.previous_frame: float | None = None
        self.background = self._background()

    def grab(self, preview: bool, source: int) -> Frame:
        now = monotonic()
        t = now - self.start
        fps = None
        if self.previous_frame is not None and now > self.previous_frame:
            fps = 1 / (now - self.previous_frame)
        self.previous_frame = now
        with self.faults.lock:
            hide = self.faults.hide_balls
        detections = []
        if not hide:
            for index, (period, phase) in enumerate(((2.75, .12), (3.05, 1.62))):
                elapsed = (t + phase) % period
                if elapsed < 1.04:
                    sign = 1 if index == 0 else -1
                    x = sign * (-2.3 + 4.45 * elapsed)
                    y = -.92 + 5.1 * elapsed - 4.903325 * elapsed ** 2
                    z = -5.4 - index * 1.4 + .65 * elapsed
                    uv = self.intrinsics.project((x, y, z))
                    radius = 10 - index * 2
                    box = self._box(*uv, radius, radius)
                    detections.append(Detection(index + 1, BALL, .99 - .035 * index, (x, y, z), box))
        for index in range(2):
            x = (-1 if index == 0 else 1) * (2.75 + .44 * math.sin(.75 * t + index))
            z = -7.2 - index * .9 + .38 * math.cos(.6 * t + index)
            y = -.74
            u, v = self.intrinsics.project((x, y, z))
            height = 420 / -z
            detections.append(Detection(index + 40, PERSON, .97, (x, y, z), self._box(u, v, height * .28, height)))
        image = self._draw(detections) if preview else None
        return Frame(t, now, source, self.intrinsics, self.pose, tuple(detections), image, camera_fps=fps)

    @staticmethod
    def _box(x: float, y: float, width: float, height: float) -> tuple[float, float, float, float]:
        return x - width, y - height, x + width, y + height

    def _background(self) -> Image.Image:
        width, height = self.intrinsics.width, self.intrinsics.height
        image = Image.new("RGB", (width, height))
        draw = ImageDraw.Draw(image)
        for y in range(height):
            if y < 211:
                value = 16 + y // 12
                color = (value, value + 12, value + 17)
            else:
                value = 31 - (y - 211) // 20
                color = (value, value + 13, value + 15)
            draw.line((0, y, width, y), fill=color)
        for index in range(-7, 8):
            draw.line((400 + index * 25, 214, 400 + index * 117, 450), fill="#395456")
        for y in (220, 229, 241, 260, 285, 320, 373, 448):
            draw.line((0, y, width, y), fill="#3a5555")
        for x in (78, 260, 447, 637):
            draw.rectangle((x, 65, x + 89, 127), fill="#25383d", outline="#4d686a")
            draw.line((x + 45, 65, x + 45, 127), fill="#4d686a")
        draw.line((0, 211, width, 211), fill="#6d8381", width=2)
        draw.line((0, 394, width, 394), fill="#7a8882", width=2)
        draw.line((400, 185, 400, 200), fill="#56706d")
        return image

    def _draw(self, objects: list[Detection]) -> Image.Image:
        image = self.background.copy()
        draw = ImageDraw.Draw(image)
        for obj in sorted(objects, key=lambda item: item.camera[2]):
            left, top, right, bottom = obj.box
            x = (left + right) / 2
            if obj.label == BALL:
                color = "#f3a354" if obj.id == 1 else "#81d9f2"
                draw.ellipse((left + 1, top + 1, right - 1, bottom - 1), fill=color, outline="#fce8bc")
                draw.ellipse((x - 4, top + 3, x, top + 7), fill="#fff4d4")
                continue
            size = right - left
            draw.ellipse((left - 5, bottom - 4, right + 6, bottom + 4), fill="#182629")
            draw.ellipse((x - size*.19, top, x + size*.19, top + size*.38), fill="#d4a787")
            draw.rounded_rectangle((left, top + size*.43, right, bottom - size*.9), 5, fill="#648882")
            draw.line((x - 4, bottom - size*1.1, x - 7, bottom), fill="#5b6974", width=7)
            draw.line((x + 4, bottom - size*1.1, x + 7, bottom), fill="#657481", width=7)
        return image

    def close(self) -> None:
        pass
