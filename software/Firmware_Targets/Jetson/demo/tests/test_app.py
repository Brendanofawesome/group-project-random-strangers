from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import asdict, replace
from pathlib import Path
from struct import pack
from tempfile import TemporaryDirectory
from threading import Event
from time import monotonic, sleep
import unittest
from unittest.mock import patch

from fastapi.testclient import TestClient
from starlette.websockets import WebSocketDisconnect

from Jetson.demo.app import create_app
from Jetson.demo.config import Calibration, SIM_MODEL, Settings, load_calibration
from Jetson.demo.runtime import Demo
from Jetson.demo.simulation import SimulatedCamera
from Jetson.I2C_Driver.I2C_Handler import I2CTransaction

ORIGIN = {"origin": "http://testserver"}


class AppTest(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.settings = Settings(testing=True, password="test-password", state_path=Path(directory.name) / "test.json",
                                 yaw_right_sign=1)
        self.app = create_app(self.settings)
        client = TestClient(self.app)
        self.http = client.__enter__()
        self.addCleanup(client.__exit__, None, None, None)

    def login(self):
        return self.http.post("/api/login", headers=ORIGIN, json={"password": self.settings.password})

    def configure(self, socket, calibration=Calibration()):
        self.assertEqual(socket.receive_json()["type"], "setup")
        socket.send_json({"type": "configure", "model": SIM_MODEL, "calibration": asdict(calibration)})
        self.assertEqual(socket.receive_json(), {"type": "ack", "action": "configure"})

    def preview(self, socket):
        socket.send_json({"type": "preview"})
        item = socket.receive_json()
        while item["type"] == "pacing":
            sleep(item["wait_ms"] / 1000)
            socket.send_json({"type": "preview"})
            item = socket.receive_json()
        self.assertEqual(item["type"], "preview")
        jpeg = socket.receive_bytes() if item["jpeg"] else None
        return item, jpeg

    def until(self, socket, condition, timeout=4):
        deadline = monotonic() + timeout
        while monotonic() < deadline:
            status, image = self.preview(socket)
            if condition(status, image):
                return status
            sleep(.045)
        self.fail(f"Timed out waiting for simulated state: {status}")

    def test_login_is_atomic_and_stream_rejects_unauthenticated_and_cross_origin(self):
        self.assertEqual(self.http.get("/api/session").status_code, 401)
        self.assertEqual(self.http.post("/api/login", json={"password": "test-password"}).status_code, 403)
        with self.assertRaises(WebSocketDisconnect):
            with self.http.websocket_connect("/live", headers=ORIGIN):
                pass
        with ThreadPoolExecutor(max_workers=2) as pool:
            replies = list(pool.map(lambda _: self.login(), range(2)))
        self.assertEqual(sorted(reply.status_code for reply in replies), [200, 409])
        cookie = next(reply for reply in replies if reply.status_code == 200).headers["set-cookie"]
        self.assertIn("HttpOnly", cookie)
        self.assertIn("samesite=strict", cookie.lower())
        with self.assertRaises(WebSocketDisconnect):
            with self.http.websocket_connect("/live", headers={"origin": "https://other.invalid"}):
                pass
        with self.http.websocket_connect("/live", headers=ORIGIN) as first:
            self.assertEqual(first.receive_json()["type"], "setup")
            with self.http.websocket_connect("/live", headers=ORIGIN) as second:
                self.assertEqual(second.receive_json()["type"], "occupied")

    def test_motion_camera_modes_faults_and_parking(self):
        self.assertEqual(self.login().status_code, 200)
        with self.http.websocket_connect("/live", headers=ORIGIN) as socket:
            self.configure(socket, Calibration(x=.12))
            self.until(socket, lambda state, image: image is not None and image.startswith(b"\xff\xd8")
                       and all(axis["connected"] for axis in state["axes"].values()))
            self.assertTrue(self.settings.state_path.is_file())
            socket.send_json({"type": "target", "axis": "pitch", "angle": 1.4, "ack": True})
            self.assertEqual(socket.receive_json()["action"], "target")
            self.until(socket, lambda status, _: abs(status["axes"]["pitch"]["angle"] - 1.4) < .02)
            socket.send_json({"type": "mode", "mode": "automatic"})
            self.assertEqual(socket.receive_json()["action"], "mode")
            socket.send_json({"type": "target", "axis": "pitch", "angle": .3})
            self.assertEqual(socket.receive_json()["type"], "error")
            self.until(socket, lambda status, _: status["target"] in (1, 2) and status["pose"]
                       and bool(status["scene"]["people"]) and bool(status["scene"]["flights"]))
            socket.send_json({"type": "simulate", "fault": "pitch-offline"})
            self.assertEqual(socket.receive_json()["action"], "simulate")
            self.until(socket, lambda status, _: not status["axes"]["pitch"]["connected"]
                       and status["axes"]["yaw"]["connected"])
            socket.send_json({"type": "simulate", "fault": "restore"})
            self.assertEqual(socket.receive_json()["action"], "simulate")
            self.until(socket, lambda status, _: status["axes"]["pitch"]["connected"])
            socket.send_json({"type": "simulate", "fault": "lost-target"})
            self.assertEqual(socket.receive_json()["action"], "simulate")
            self.until(socket, lambda status, _: status["target"] is None and all(
                axis["angle"] is not None and abs(axis["angle"]) < .025 for axis in status["axes"].values()))
            socket.send_json({"type": "preview"})
            self.assertEqual(socket.receive_json()["type"], "pacing")
        self.assertEqual(self.http.post("/api/logout", headers=ORIGIN).status_code, 200)
        self.assertEqual(self.http.get("/api/session").status_code, 401)

    def test_open_page_stays_signed_in_without_heartbeats_and_reconnects(self):
        self.assertEqual(self.login().status_code, 200)
        with self.http.websocket_connect("/live", headers=ORIGIN) as socket:
            self.configure(socket)
            with patch("Jetson.demo.session.monotonic", return_value=monotonic() + 86_400):
                self.assertEqual(self.http.get("/api/session").status_code, 200)
                self.assertEqual(self.login().status_code, 409)
                self.assertTrue(self.app.state.demo.connected)
                self.preview(socket)
        self.assertEqual(self.http.get("/api/session").status_code, 200)
        self.assertFalse(self.app.state.demo.connected)
        with self.http.websocket_connect("/live", headers=ORIGIN) as reconnected:
            self.assertEqual(reconnected.receive_json()["type"], "setup")

    def test_page_close_releases_session_and_checks_page_ownership(self):
        self.assertEqual(self.login().status_code, 200)
        with patch("Jetson.demo.app.PAGE_CLOSE_GRACE_S", .03):
            with self.http.websocket_connect("/live", headers=ORIGIN) as socket:
                owner = socket.receive_json()["connection_id"]
                self.assertEqual(self.http.post("/api/page-close", json={"connection_id": owner}).status_code, 403)
                self.http.post("/api/page-close", headers=ORIGIN, json={"connection_id": "another page"})
                self.assertTrue(self.app.state.demo.connected)
                socket.close(code=1000, reason="page closed")
                deadline = monotonic() + 1
                while self.http.get("/api/session").status_code == 200 and monotonic() < deadline:
                    sleep(.01)
                self.assertEqual(self.http.get("/api/session").status_code, 401)
            self.assertEqual(self.login().status_code, 200)

    def test_page_refresh_retains_session_and_ignores_previous_page_close(self):
        self.assertEqual(self.login().status_code, 200)
        with patch("Jetson.demo.app.PAGE_CLOSE_GRACE_S", .03):
            with self.http.websocket_connect("/live", headers=ORIGIN) as first:
                old_owner = first.receive_json()["connection_id"]
                result = self.http.post("/api/page-close", headers=ORIGIN, json={"connection_id": old_owner})
                self.assertEqual(result.status_code, 200)
                self.assertFalse(self.app.state.demo.connected)
                with self.http.websocket_connect("/live", headers=ORIGIN) as refreshed:
                    new_owner = refreshed.receive_json()["connection_id"]
                    self.assertNotEqual(old_owner, new_owner)
                    self.http.post("/api/page-close", headers=ORIGIN, json={"connection_id": old_owner})
                    sleep(.06)
                    self.assertEqual(self.http.get("/api/session").status_code, 200)
                    self.assertTrue(self.app.state.demo.connected)
                    self.preview(refreshed)

    def test_calibration_settings_save_validate_and_survive_restart(self):
        self.assertEqual(self.login().status_code, 200)
        demo = self.app.state.demo
        first = Calibration(x=.3, y=-.2, z=1.1, pitch=10, yaw=-15, roll=3)
        with self.http.websocket_connect("/live", headers=ORIGIN) as socket:
            self.assertEqual(socket.receive_json()["type"], "setup")
            socket.send_json({"type": "calibration", "calibration": asdict(first)})
            self.assertEqual(socket.receive_json(), {"type": "ack", "action": "calibration", "calibration": asdict(first)})
            self.assertFalse(demo.camera_requested)
            socket.send_json({"type": "configure", "model": SIM_MODEL, "calibration": asdict(first)})
            self.assertEqual(socket.receive_json()["action"], "configure")
            revision = demo.camera_revision
            socket.send_json({"type": "mode", "mode": "automatic"})
            self.assertEqual(socket.receive_json()["action"], "mode")
            updated = Calibration(x=-.8, y=.5, z=2, pitch=-5, yaw=30, roll=8)
            socket.send_json({"type": "calibration", "calibration": asdict(updated)})
            self.assertEqual(socket.receive_json()["calibration"], asdict(updated))
            self.assertEqual(demo.calibration, updated)
            self.assertEqual(demo.camera_revision, revision)
            self.assertEqual(demo.mode, "automatic")
            self.assertEqual(load_calibration(self.settings.state_path), (updated, SIM_MODEL))
            saved_bytes = self.settings.state_path.read_bytes()
            socket.send_json({"type": "calibration", "calibration": {**asdict(updated), "yaw": 361}})
            self.assertEqual(socket.receive_json()["type"], "error")
            self.assertEqual(demo.calibration, updated)
            self.assertEqual(self.settings.state_path.read_bytes(), saved_bytes)
            with patch("Jetson.demo.runtime.save_calibration", side_effect=OSError("Disk is read-only")):
                socket.send_json({"type": "calibration", "calibration": asdict(first)})
                self.assertEqual(socket.receive_json()["type"], "error")
            self.assertEqual(demo.calibration, updated)
        restored = Demo(self.settings)
        self.assertEqual(restored.setup_info()["calibration"], asdict(updated))
        self.assertEqual(restored.saved_model, SIM_MODEL)

    def test_gimbal_origin_and_camera_landmark_follow_saved_calibration(self):
        self.assertEqual(self.login().status_code, 200)
        with self.http.websocket_connect("/live", headers=ORIGIN) as socket:
            self.assertEqual(socket.receive_json()["type"], "setup")
            state, _ = self.preview(socket)
            self.assertEqual(state["scene"]["landmarks"][0], {"label": "Gimbal", "point": [0, 0, 0]})
            calibration = Calibration(x=1.2, y=.5, z=-.7, yaw=35)
            socket.send_json({"type": "calibration", "calibration": asdict(calibration)})
            self.assertEqual(socket.receive_json()["action"], "calibration")
            state, _ = self.preview(socket)
            self.assertFalse(state["pose"])
            self.assertEqual(state["scene"]["landmarks"][1], {"label": "Camera", "point": [1.2, .5, -.7]})
            socket.send_json({"type": "configure", "model": SIM_MODEL, "calibration": asdict(calibration)})
            self.assertEqual(socket.receive_json()["action"], "configure")
            state = self.until(socket, lambda status, _: status["pose"] and bool(status["scene"]["people"]))
            self.assertEqual(state["scene"]["landmarks"], [
                {"label": "Gimbal", "point": [0, 0, 0]}, {"label": "Camera", "point": [1.2, .5, -.7]},
            ])

    def test_led_controls_have_independent_arms_and_work_in_automatic_mode(self):
        self.assertEqual(self.login().status_code, 200)
        demo = self.app.state.demo
        with self.http.websocket_connect("/live", headers=ORIGIN) as socket:
            self.configure(socket)

            def command(controller, operation, value=None):
                socket.send_json({"type": "led", "controller": controller, "operation": operation, "value": value})
                return socket.receive_json()

            self.assertEqual(command("percentage", "percentage", 10)["type"], "error")
            self.assertEqual(command("button", "activate")["type"], "error")
            self.assertEqual(command("percentage", "arm", True)["type"], "ack")
            self.until(socket, lambda status, _: status["leds"]["percentage"]["armed"])
            self.assertEqual(command("percentage", "percentage", 20)["type"], "ack")
            self.until(socket, lambda status, _: status["leds"]["percentage"]["percentage"] == 20)
            self.assertEqual(command("button", "arm", True)["type"], "ack")
            self.until(socket, lambda status, _: status["leds"]["button"]["armed"])
            socket.send_json({"type": "mode", "mode": "automatic"})
            self.assertEqual(socket.receive_json()["action"], "mode")
            self.assertEqual(command("percentage", "percentage", 12.5)["type"], "ack")
            self.assertEqual(command("button", "activate")["type"], "ack")
            self.until(socket, lambda status, _: status["leds"]["percentage"]["percentage"] == 12.5
                       and status["leds"]["button"]["activations"] == 1)
            socket.send_json({"type": "target", "axis": "pitch", "angle": .3})
            self.assertEqual(socket.receive_json()["type"], "error")
            for invalid in (-.1, 30.1, True, "10"):
                self.assertEqual(command("percentage", "percentage", invalid)["type"], "error")
            self.assertEqual(command("percentage", "arm", False)["type"], "ack")
            state = self.until(socket, lambda status, _: not status["leds"]["percentage"]["armed"])
            self.assertTrue(state["leds"]["button"]["armed"])
            self.assertEqual(command("percentage", "percentage", 2)["type"], "error")
            self.assertEqual(command("button", "activate")["type"], "ack")
            self.until(socket, lambda status, _: status["leds"]["button"]["activations"] == 2)
        deadline = monotonic() + 1
        while monotonic() < deadline and demo.led_driver.snapshot()["button"]["armed"]:
            sleep(.01)
        self.assertFalse(demo.led_driver.snapshot()["button"]["armed"])

    def test_led_setpoints_coalesce_and_disarming_cancels_queued_button(self):
        self.assertEqual(self.login().status_code, 200)
        demo = self.app.state.demo
        with self.http.websocket_connect("/live", headers=ORIGIN) as socket:
            self.configure(socket)
            for controller in ("percentage", "button"):
                demo.control_led(controller, "arm", True)
                demo.led_pending[(controller, "arm")].result(1)
            started, release = Event(), Event()

            def block_worker(_transfer):
                started.set()
                release.wait(1)

            barrier = demo.bus.submit(block_worker)
            self.assertTrue(started.wait(.5))
            try:
                for percentage in range(21):
                    demo.control_led("percentage", "percentage", percentage)
                demo.control_led("button", "activate")
                with self.assertRaises(ValueError):
                    demo.control_led("button", "activate")
                demo.control_led("button", "arm", False)
            finally:
                release.set()
            barrier.result(1)
            demo.led_pending[("percentage", "percentage")].result(1)
            demo.led_pending[("button", "arm")].result(1)
            self.assertEqual(demo.led_driver.snapshot()["percentage"]["percentage"], 20)
            self.assertEqual(demo.led_driver.snapshot()["button"], {"armed": False, "activations": 0})

    def test_failed_led_button_action_is_reported_without_retry(self):
        self.assertEqual(self.login().status_code, 200)
        demo = self.app.state.demo
        with self.http.websocket_connect("/live", headers=ORIGIN) as socket:
            self.configure(socket)
            demo.control_led("button", "arm", True)
            demo.led_pending[("button", "arm")].result(1)
            with patch.object(demo.led_driver, "activate", side_effect=TimeoutError("Injected LED timeout")) as action:
                socket.send_json({"type": "led", "controller": "button", "operation": "activate"})
                self.assertEqual(socket.receive_json()["type"], "ack")
                state = self.until(socket, lambda status, _: status["leds"]["button"]["error"] is not None)
                self.assertIn("Injected LED timeout", state["leds"]["button"]["error"])
                self.assertEqual(action.call_count, 1)

    def test_led_connection_grace_covers_both_outputs_and_expires_at_dispatch(self):
        demo = Demo(replace(self.settings, testing=False, i2c_failure_grace_s=2))
        demo.connected = True
        transactions = []
        queue = []
        registers = {0x00: b"\x01", 0x10: b"\x01", 0x11: pack("<f", 5), 0x1D: b"\x01"}

        def transfer(transaction):
            transactions.append(transaction.registerAddress)
            if transaction.readCount:
                return registers[transaction.registerAddress]
            return b""

        def disconnected(transaction):
            transactions.append(transaction.registerAddress)
            raise OSError("injected LED bus failure")

        def submit(callback, **_options):
            future = Future()
            queue.append((callback, future))
            return future

        def run_next(transport):
            callback, future = queue.pop(0)
            future.set_running_or_notify_cancel()
            try:
                future.set_result(callback(transport))
            except Exception as error:
                future.set_exception(error)
            return future

        def status():
            return demo.preview()[0]["led_connection"]

        with patch.object(demo.bus, "submit", side_effect=submit), \
             patch("Jetson.demo.runtime.monotonic", return_value=100) as clock:
            self.assertTrue(status()["waiting"])
            with self.assertRaisesRegex(ValueError, "first readback"):
                demo.control_led("percentage", "arm", True)
            demo._poll_led(transfer)
            self.assertTrue(status()["connected"])

            demo.control_led("button", "activate")
            with self.assertRaises(OSError):
                run_next(disconnected).result()
            self.assertFalse(status()["connected"])
            self.assertTrue(status()["controls_enabled"])
            clock.return_value = 101.9
            demo.control_led("percentage", "percentage", 8)
            run_next(transfer).result()
            self.assertTrue(status()["connected"])
            self.assertEqual(transactions.count(0x1E), 1)

            clock.return_value = 102
            with self.assertRaises(OSError):
                demo._poll_led(disconnected)
            clock.return_value = 103.9
            with self.assertRaises(OSError):
                demo._poll_led(disconnected)
            demo.control_led("button", "activate")
            clock.return_value = 104
            self.assertFalse(status()["controls_enabled"])
            with self.assertRaisesRegex(ValueError, "offline"):
                run_next(transfer).result()
            with self.assertRaisesRegex(ValueError, "offline"):
                demo.control_led("percentage", "percentage", 8)
            self.assertEqual(transactions.count(0x1E), 1)
            demo._poll_led(transfer)
            self.assertTrue(status()["connected"])
            self.assertTrue(status()["controls_enabled"])

    def test_shared_camera_fps_preserves_the_source_value_and_clears_on_stop(self):
        self.assertEqual(self.login().status_code, 200)
        original_grab = SimulatedCamera.grab

        def grab_with_fps(camera, preview, source):
            return replace(original_grab(camera, preview, source), camera_fps=37.25)

        with patch.object(SimulatedCamera, "grab", new=grab_with_fps):
            with self.http.websocket_connect("/live", headers=ORIGIN) as socket:
                self.assertEqual(socket.receive_json()["type"], "setup")
                before, _ = self.preview(socket)
                self.assertEqual(before["fps"], {"camera": None})
                socket.send_json({"type": "configure", "model": SIM_MODEL, "calibration": asdict(Calibration())})
                self.assertEqual(socket.receive_json()["action"], "configure")
                state = self.until(socket, lambda status, _: status["fps"]["camera"] is not None)
                self.assertEqual(state["fps"], {"camera": 37.25})
                self.assertEqual(self.preview(socket)[0]["fps"], {"camera": 37.25})
        stopped, _ = self.app.state.demo.preview()
        self.assertEqual(stopped["fps"], {"camera": None})

    def test_mode_transition_defers_new_mode_and_cancels_pending_other_axis(self):
        self.assertEqual(self.login().status_code, 200)
        demo = self.app.state.demo
        with self.http.websocket_connect("/live", headers=ORIGIN) as socket:
            self.configure(socket)
            self.until(socket, lambda status, _: all(axis["connected"] for axis in status["axes"].values()))
            started, release = Event(), Event()
            bus = demo.bus._transport
            original = bus.transfer
            def stalled(address, payload, count):
                if address == 0x55 and payload[0] == 2 and len(payload) == 5:
                    started.set()
                    release.wait(.8)
                return original(address, payload, count)
            bus.transfer = stalled
            try:
                demo.manual("pitch", angle=.5)
                self.assertTrue(started.wait(.5))
                demo.manual("yaw", angle=2)
                demo.change_mode("automatic")
                self.assertEqual(demo.mode, "manual")
                self.assertEqual(demo.pending_mode, "automatic")
                self.assertIsNone(demo.axes["yaw"].pending)
                with self.assertRaises(ValueError):
                    demo.manual("yaw", angle=2)
            finally:
                release.set()
            self.until(socket, lambda status, _: status["mode"] == "automatic")

    def test_initialization_failure_is_independent_and_disconnect_parks(self):
        demo = self.app.state.demo
        demo.faults.set_fault("pitch-offline")
        self.assertEqual(self.login().status_code, 200)
        with self.http.websocket_connect("/live", headers=ORIGIN) as socket:
            self.configure(socket)
            self.until(socket, lambda status, _: status["axes"]["yaw"]["connected"]
                       and not status["axes"]["pitch"]["connected"])
            socket.send_json({"type": "target", "axis": "yaw", "angle": 1.0, "ack": True})
            self.assertEqual(socket.receive_json()["action"], "target")
            self.until(socket, lambda status, _: abs(status["axes"]["yaw"]["angle"] - 1.0) < .02)
        deadline = monotonic() + 2
        while monotonic() < deadline:
            status, _ = demo.preview()
            if abs(status["axes"]["yaw"]["angle"]) < .02:
                break
            sleep(.02)
        else:
            self.fail("Connected yaw controller failed to park after socket closed")

    def test_any_successful_axis_transaction_resets_failure_grace(self):
        demo = Demo(self.settings)
        state = demo.axes["pitch"]
        state.angle = 1
        transfer = demo._axis_transfer("pitch", lambda transaction: b"\x00" * transaction.readCount)
        operations = (
            I2CTransaction(0x55, 0, readCount=1),
            I2CTransaction(0x55, 1, readCount=4),
            I2CTransaction(0x55, 2, readCount=4),
            I2CTransaction(0x55, 2, b"\x00\x00\x00\x00"),
        )
        for transaction in operations:
            state.failed(100, OSError("injected"))
            self.assertFalse(state.controllable(103, 2))
            transfer(transaction)
            self.assertIsNone(state.failure_since)
            self.assertTrue(state.ready)
            self.assertTrue(state.controllable(103, 2))
        self.assertIsNone(demo.axes["yaw"].failure_since)

    def test_manual_controls_survive_a_failure_streak_until_grace_expires(self):
        self.assertEqual(self.login().status_code, 200)
        demo = self.app.state.demo
        demo.settings = replace(demo.settings, i2c_failure_grace_s=.5, stale_s=.03)
        with self.http.websocket_connect("/live", headers=ORIGIN) as socket:
            self.configure(socket)
            self.until(socket, lambda status, _: all(axis["connected"] for axis in status["axes"].values()))
            demo.faults.set_fault("pitch-offline")
            state = self.until(socket, lambda status, _: not status["axes"]["pitch"]["connected"])
            self.assertTrue(state["axes"]["pitch"]["controls_enabled"])
            for angle in (1.1, 1.3):
                socket.send_json({"type": "target", "axis": "pitch", "angle": angle, "ack": True})
                self.assertEqual(socket.receive_json()["type"], "ack")
            state = self.until(socket, lambda status, _: not status["axes"]["pitch"]["controls_enabled"])
            self.assertTrue(state["axes"]["yaw"]["controls_enabled"])
            socket.send_json({"type": "target", "axis": "pitch", "angle": .5, "ack": True})
            self.assertEqual(socket.receive_json()["type"], "error")
            demo.faults.set_fault("restore")
            state = self.until(socket, lambda status, _: status["axes"]["pitch"]["connected"]
                               and status["axes"]["pitch"]["controls_enabled"])
            self.assertLess(abs(state["axes"]["pitch"]["angle"]), .02)

    def test_timed_out_write_is_read_back_and_not_replayed(self):
        self.assertEqual(self.login().status_code, 200)
        demo = self.app.state.demo
        with self.http.websocket_connect("/live", headers=ORIGIN) as socket:
            self.configure(socket)
            self.until(socket, lambda status, _: all(axis["connected"] for axis in status["axes"].values()))
            identities = []
            bus = demo.bus._transport
            original = bus.transfer

            def timeout_after_write(address, payload, read_count):
                response = original(address, payload, read_count)
                if address == 0x54 and payload[:1] == b"\x02":
                    identities.append((len(payload), read_count))
                    if len(payload) == 5:
                        raise TimeoutError("controller may have applied the write")
                return response

            bus.transfer = timeout_after_write
            demo.manual("yaw", angle=.8)
            self.until(socket, lambda status, _: abs(status["axes"]["yaw"]["angle"] - .8) < .025
                       and status["axes"]["yaw"]["target"] is not None)
            self.assertEqual(identities, [(5, 0), (1, 4)])
            bus.transfer = original
