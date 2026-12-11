from pathlib import Path
from collections import deque
from copy import deepcopy
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock, patch
import importlib
from tempfile import TemporaryDirectory
import math
import subprocess
import sys
import unittest

import numpy as np

from Jetson.demo.config import Calibration, Settings, load_calibration, save_calibration
from Jetson.demo.tracking import Histories, TargetTracker, aim_angles, camera_in_base, scene_in_gimbal
from Jetson.demo.vision import BALL, PERSON, Detection, Frame, Intrinsics, Pose, ZedCamera, encode_preview
from Jetson.software_predictor.projectileMotion import BallMeasurement, fit_recent_trajectory

K = Intrinsics(80, 80, 45, 25, 90, 50)
IDENTITY = Pose(np.eye(3), np.zeros(3))


def observed(time, detections=(), pose=IDENTITY, source=1):
    return Frame(time, time, source, K, pose, tuple(detections), None)


class TrackingTest(unittest.TestCase):
    def test_zed_camera_forwards_sdk_frame_rate_without_recalculation(self):
        timestamp = SimpleNamespace(get_nanoseconds=lambda: 1_000_000_000)
        sdk = SimpleNamespace(ERROR_CODE=SimpleNamespace(SUCCESS=0), TIME_REFERENCE=SimpleNamespace(IMAGE=0))
        with patch.dict(sys.modules, {"pyzed": ModuleType("pyzed"), "pyzed.sl": sdk}):
            module = importlib.import_module("Jetson.software_predictor.ZedHandler")
            handler = object.__new__(module.ZedHandler)
            handler._zed = SimpleNamespace(
                grab=Mock(return_value=0), get_timestamp=Mock(return_value=timestamp),
                get_current_fps=Mock(side_effect=[37.25, 0.0, float("nan")]),
            )
            handler._runtime = object()
            handler._measure_framerate = True
            handler._timing_samples_fps = deque(maxlen=120)
            handler._objects = SimpleNamespace(timestamp=timestamp, is_new=True)
            handler.get_camera_intrinsics = Mock(return_value=K)
            handler.get_objects = Mock(return_value=([], 1_000_000_000))
            handler.get_boxes = Mock(return_value=[])
            handler.get_camera_pose = Mock(return_value=None)
            with patch.object(module, "ZedHandler", return_value=handler) as factory:
                camera = ZedCamera(Path("sample.onnx"), confidence=25, fps=60)
                self.assertTrue(factory.call_args.kwargs["measure_framerate"])
                self.assertEqual(camera.grab(False, 1).camera_fps, 37.25)
                self.assertEqual(camera.grab(False, 1).camera_fps, 0.0)
                self.assertIsNone(camera.grab(False, 1).camera_fps)
                self.assertEqual(handler._zed.get_current_fps.call_count, 3)

    def test_hardware_free_import(self):
        result = subprocess.run([sys.executable, "-B", "-c",
                                 'import sys; from Jetson.demo.app import create_app; '
                                 'assert all(name not in sys.modules for name in ("pyzed", "smbus2", "cv2"))'],
                                capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_ballistic_fit_and_non_projectile_rejection(self):
        times = np.linspace(0, .55, 20)
        ball = [BallMeasurement(float(t), (1+t, 2+2*t-4.903325*t*t, -5-t)) for t in times]
        fit, _ = fit_recent_trajectory(ball)
        self.assertIsNotNone(fit)
        np.testing.assert_allclose(fit.predict(.7)[0], (1.7, 3.4-4.903325*.49, -5.7), atol=1e-10)
        linear = [BallMeasurement(float(t), (1+t, 2+t, -5-t)) for t in times]
        self.assertIsNone(fit_recent_trajectory(linear)[0])

    def test_geometry_and_persistence(self):
        self.assertEqual(aim_angles((0, -2, 0), .3, 1), (0, .3))
        np.testing.assert_allclose(aim_angles((3, 0, 0), 0, 1), (math.pi/2, math.pi/2))
        np.testing.assert_allclose(aim_angles((3, 0, 0), 0, -1), (math.pi/2, 3*math.pi/2))
        transform, offset = camera_in_base(Calibration(x=1, y=2, z=3, yaw=90))
        np.testing.assert_allclose(transform @ [0, 0, -1] + offset, [2, 2, 3])
        with TemporaryDirectory() as directory:
            path = Path(directory) / "demo" / "state.json"
            offsets = Calibration(x=1, pitch=-15)
            save_calibration(path, offsets, "sample.onnx")
            self.assertEqual(load_calibration(path), (offsets, "sample.onnx"))
        with self.assertRaises(ValueError):
            Calibration.parse(dict(x=float("nan"), y=0, z=0, pitch=0, yaw=0, roll=0))

    def test_gimbal_scene_transforms_histories_people_and_all_trajectories(self):
        pose = Pose(np.array(((1, 0, 0), (0, 0, -1), (0, 1, 0))), np.array((10, 20, 30)))
        points = [(11, 23, 32), (10.5, 24, 29.8)]
        scene = {
            "balls": [{"id": 3, "current": True, "points": points}],
            "people": [{"id": 40, "point": points[1]}],
            "flights": [{"id": 1, "ball": 3, "points": points, "live": False}],
            "active": [{"id": 2, "ball": 3, "points": points, "live": True}],
        }
        original = deepcopy(scene)
        converted = scene_in_gimbal(scene, Calibration(x=1, y=2, z=3, yaw=90), pose)
        for name in ("balls", "flights", "active"):
            np.testing.assert_allclose(converted[name][0]["points"], [[4, 4, 4], [5, 1.8, 3.5]])
        np.testing.assert_allclose(converted["people"][0]["point"], [5, 1.8, 3.5])
        self.assertEqual(converted["landmarks"], [
            {"label": "Gimbal", "point": [0, 0, 0]}, {"label": "Camera", "point": [1, 2, 3]},
        ])
        self.assertEqual(scene, original)

    def test_camera_and_gimbal_landmarks_exist_without_world_pose(self):
        scene = {"balls": [{"points": [[1, 2, 3]]}], "people": [], "flights": [], "active": []}
        converted = scene_in_gimbal(scene, Calibration(), None)
        self.assertEqual(converted["balls"], [])
        self.assertEqual(converted["landmarks"], [
            {"label": "Gimbal", "point": [0, 0, 0]}, {"label": "Camera", "point": [0, 0, 0]},
        ])

    def test_target_sticks_then_reacquires_without_chasing_missing_target(self):
        tracker = TargetTracker(Settings(True, "test", lost_target_s=.20))
        first = Detection(3, BALL, .95, (.15, 0, -4), None)
        second = Detection(4, BALL, .95, (0, 0, -4), None)
        self.assertEqual(tracker.select(observed(1, [first]), 1), first)
        self.assertEqual(tracker.select(observed(1.05, [first, second]), 1.05), first)
        self.assertIsNone(tracker.select(observed(1.12, [second]), 1.12))
        self.assertEqual(tracker.target, first)
        self.assertEqual(tracker.select(observed(1.31, [second]), 1.31), second)

    def test_histories_are_bounded_and_flights_are_distinct(self):
        state = Histories()
        for flight in range(4):
            for index in range(24):
                t = index * .025
                balls = [Detection(label, BALL, .95, (label+t, 2+2*t-4.903325*t*t, -5), None)
                         for label in ([1, 2] if flight == 0 else [1])]
                person = Detection(40, PERSON, .99, (0, t, -4), None)
                state.ingest(observed(flight*2+t, balls + [person]))
                state.fit()
            scene = state.snapshot()
            self.assertEqual(len(scene["balls"][0]["points"]), 10)
            self.assertEqual(len(scene["people"]), 1)
            self.assertAlmostEqual(scene["people"][0]["point"][1], .575)
            self.assertLessEqual(len(scene["flights"]), 3)
        self.assertEqual(len(state.snapshot()["flights"]), 3)
        self.assertEqual(len({flight["id"] for flight in state.snapshot()["flights"]}), 3)
        state.ingest(observed(10, pose=None))
        self.assertEqual(state.snapshot()["people"], [])
        self.assertEqual(state.snapshot()["active"], [])
        state.ingest(observed(0, source=2))
        self.assertEqual(state.snapshot()["flights"], [])

    def test_jpeg_adapter_accepts_bgra_and_overlays_current_detection(self):
        pixels = np.zeros((50, 90, 4), dtype=np.uint8)
        pixels[:, :, 2] = 110
        frame = Frame(1, 1, 1, K, IDENTITY, (Detection(3, BALL, .9, (0, 0, -4), (30, 21, 44, 36)),), pixels)
        encoded = encode_preview(frame, 3, {3: [(0, 0, -4), (.15, .2, -4)]})
        self.assertTrue(encoded.startswith(b"\xff\xd8"))
        self.assertTrue(encoded.endswith(b"\xff\xd9"))
