"""Fixed-camera aiming and bounded world-space ball history."""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import math

import numpy as np

from ..software_predictor.projectileMotion import BallMeasurement, fit_recent_trajectory
from .config import Calibration, PITCH_MAX, Settings, YAW_PERIOD
from .vision import BALL, PERSON, Detection, Frame, Pose, Vec3

MAX_TRACKS = 32
MAX_SAMPLES = 30
MAX_DISPLAY_POINTS = 10
PREDICTION_SAMPLES = 25
TRACK_TIMEOUT = .55
FLIGHT_GAP = .25
MAX_SAMPLE_SPEED = 50.0


def _rotation(axis: str, angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    if axis == "x":
        return np.array(((1, 0, 0), (0, c, -s), (0, s, c)))
    if axis == "y":
        return np.array(((c, 0, s), (0, 1, 0), (-s, 0, c)))
    return np.array(((c, -s, 0), (s, c, 0), (0, 0, 1)))


def camera_in_base(calibration: Calibration) -> tuple[np.ndarray, np.ndarray]:
    pitch, yaw, roll = map(math.radians, (calibration.pitch, calibration.yaw, calibration.roll))
    # Column vectors. Roll about +Z, raise about +X, turn right about -Y.
    rotation = _rotation("y", -yaw) @ _rotation("x", pitch) @ _rotation("z", roll)
    return rotation, np.array((calibration.x, calibration.y, calibration.z))


def scene_in_gimbal(scene: dict, calibration: Calibration, pose: Pose | None) -> dict:
    """Express the rendered world-space scene in the calibrated gimbal base frame."""
    camera_rotation, camera_offset = camera_in_base(calibration)
    result = {
        "balls": [], "people": [], "flights": [], "active": [],
        "landmarks": [
            {"label": "Gimbal", "point": [0.0, 0.0, 0.0]},
            {"label": "Camera", "point": camera_offset.tolist()},
        ],
    }
    if pose is None:
        return result

    # p_base = R_base_camera R_world_camera.T (p_world - t_world_camera) + t_base_camera.
    world_rotation = camera_rotation @ pose.rotation.T
    world_offset = camera_offset - world_rotation @ pose.translation

    def transform(points) -> list[list[float]]:
        values = np.asarray(points, dtype=float).reshape(-1, 3)
        return (values @ world_rotation.T + world_offset).tolist()

    for name in ("balls", "flights", "active"):
        result[name] = [{**item, "points": transform(item["points"])} for item in scene[name]]
    result["people"] = [{**item, "point": transform([item["point"]])[0]} for item in scene["people"]]
    return result


def shortest_angle(target: float, current: float) -> float:
    return (target - current + math.pi) % math.tau - math.pi


def aim_angles(point: Vec3, current_yaw: float, yaw_right_sign: int) -> tuple[float, float] | None:
    x, y, z = point
    horizontal = math.hypot(x, z)
    if math.hypot(horizontal, y) < .05:
        return None
    pitch = math.atan2(horizontal, -y)
    yaw = current_yaw if horizontal < .025 else math.atan2(x, -z) * yaw_right_sign
    # The principal solution gives a continuous pitch in [0, pi] and avoids a flip over the top.
    return min(PITCH_MAX, pitch), yaw % YAW_PERIOD


class TargetTracker:
    def __init__(self, settings: Settings):
        self.settings = settings
        self.target: Detection | None = None
        self.last_seen = float("-inf")
        self.smoothed: tuple[float, float] | None = None
        self.last_control: float | None = None

    def reset(self) -> None:
        self.target = None
        self.last_seen = float("-inf")
        self.smoothed = None
        self.last_control = None

    def select(self, frame: Frame | None, now: float) -> Detection | None:
        candidates = []
        if frame is not None and now - frame.received <= self.settings.stale_s:
            candidates = [item for item in frame.detections if item.label == BALL and item.camera is not None
                          and item.confidence >= self.settings.confidence / 100]
        if self.target is not None:
            matches = [item for item in candidates if item.id >= 0 and item.id == self.target.id]
            if not matches and self.target.id < 0:
                matches = [item for item in candidates if math.dist(item.camera, self.target.camera) < .5]
                matches.sort(key=lambda item: math.dist(item.camera, self.target.camera))
            if matches:
                self.target = matches[0]
                self.last_seen = frame.received
                return self.target
            if now - self.last_seen <= self.settings.lost_target_s:
                return None
            self.reset()
        if not candidates:
            return None

        def score(item: Detection) -> float:
            x, y, z = item.camera
            return math.hypot(x, y) / -z + .2 * (1 - item.confidence)

        self.target = min(candidates, key=score)
        self.last_seen = frame.received
        return self.target

    def corrections(self, target: Detection, calibration: Calibration, pitch: float, yaw: float,
                    now: float, yaw_right_sign: int) -> dict[str, float]:
        rotation, offset = camera_in_base(calibration)
        angles = aim_angles(tuple(rotation @ target.camera + offset), yaw, yaw_right_sign)
        if angles is None:
            return {}
        desired_pitch, desired_yaw = angles
        alpha = self.settings.control_smoothing
        if self.smoothed is not None:
            old_pitch, old_yaw = self.smoothed
            desired_pitch = old_pitch + alpha * (desired_pitch - old_pitch)
            desired_yaw = (old_yaw + alpha * shortest_angle(desired_yaw, old_yaw)) % math.tau
        self.smoothed = desired_pitch, desired_yaw
        dt = 1 / self.settings.control_hz if self.last_control is None else min(.1, now - self.last_control)
        self.last_control = now
        step = self.settings.auto_rad_per_s * dt
        targets = {}
        for axis, angle, error in (("pitch", pitch, desired_pitch - pitch),
                                   ("yaw", yaw, shortest_angle(desired_yaw, yaw))):
            if abs(error) > self.settings.ball_deadband_rad:
                delta = max(-step, min(step, self.settings.auto_gain * error))
                targets[axis] = clamp_angle(axis, angle + delta)
        return targets


def clamp_angle(axis: str, angle: float) -> float:
    return min(PITCH_MAX, max(0.0, angle)) if axis == "pitch" else angle % YAW_PERIOD


@dataclass(slots=True)
class Flight:
    sequence: int
    ball: int
    points: list[Vec3]
    last_good: float


@dataclass(slots=True)
class BallHistory:
    samples: deque[BallMeasurement] = field(default_factory=lambda: deque(maxlen=MAX_SAMPLES))
    last_seen: float = 0.0
    last_fit: float | None = None
    current: list[Vec3] | None = None
    flight: Flight | None = None


class Histories:
    def __init__(self):
        self.balls: dict[int, BallHistory] = {}
        self.flights: deque[Flight] = deque(maxlen=3)
        self.serial = 0
        self.source: int | None = None
        self.time: float | None = None
        self.pose = None
        self.people: list[dict] = []
        self.current_ids: set[int] = set()

    def ingest(self, frame: Frame) -> None:
        if self.source != frame.source or (self.time is not None and frame.time < self.time):
            self.__init__()
            self.source = frame.source
        if frame.pose is not None and self.pose is not None:
            offset = np.linalg.norm(frame.pose.translation - self.pose.translation)
            rotation = float(np.trace(frame.pose.rotation.T @ self.pose.rotation))
            if offset > .15 or rotation < 2.98:
                self.__init__()
                self.source = frame.source
        if frame.pose is not None:
            self.pose = frame.pose
        self.time = frame.time
        self.people = []
        self.current_ids.clear()
        if frame.pose is None:
            return
        self.balls = {key: ball for key, ball in self.balls.items() if frame.time - ball.last_seen <= TRACK_TIMEOUT}
        for item in frame.detections:
            if item.camera is None:
                continue
            point = frame.pose.world(item.camera)
            if item.label == PERSON:
                if len(self.people) < MAX_TRACKS:
                    self.people.append({"id": item.id, "point": point})
                continue
            if item.label != BALL or item.id < 0:
                continue
            if item.id not in self.balls:
                if len(self.balls) >= MAX_TRACKS:
                    continue
                self.balls[item.id] = BallHistory()
            ball = self.balls[item.id]
            self.current_ids.add(item.id)
            ball.last_seen = frame.time
            if ball.samples:
                last = ball.samples[-1]
                dt = frame.time - last.timestamp
                if dt <= 0:
                    continue
                if dt > FLIGHT_GAP or math.dist(last.position, point) / dt > MAX_SAMPLE_SPEED:
                    ball.samples.clear()
                    ball.current = None
                    ball.flight = None
            ball.samples.append(BallMeasurement(frame.time, point))

    def fit(self) -> None:
        for ball_id in self.current_ids:
            track = self.balls[ball_id]
            sample_time = track.samples[-1].timestamp
            if sample_time == track.last_fit:
                continue
            track.last_fit = sample_time
            fit, _ = fit_recent_trajectory(track.samples)
            if fit is None:
                track.current = None
                continue
            future = np.linspace(sample_time, sample_time + .8, PREDICTION_SAMPLES)
            track.current = [tuple(point) for point in fit.predict(future)]
            if track.flight is None or sample_time - track.flight.last_good > FLIGHT_GAP:
                self.serial += 1
                track.flight = Flight(self.serial, ball_id, track.current, sample_time)
                self.flights.append(track.flight)
            else:
                track.flight.points = track.current
                track.flight.last_good = sample_time

    def paths(self) -> dict[int, list[Vec3]]:
        return {key: ball.current for key, ball in self.balls.items()
                if key in self.current_ids and ball.current is not None}

    def snapshot(self, live: bool = True) -> dict:
        return {
            "balls": [{"id": key, "current": live and key in self.current_ids,
                       "points": [item.position for item in list(ball.samples)[-MAX_DISPLAY_POINTS:]]}
                      for key, ball in self.balls.items()],
            "people": self.people if live else [],
            "flights": [{"id": flight.sequence, "ball": flight.ball, "points": flight.points, "live": False}
                        for flight in self.flights if flight.points],
            "active": [{"id": self.balls[key].flight.sequence, "ball": key, "points": points, "live": True}
                       for key, points in self.paths().items()] if live else [],
        }
