"""Own camera processing and arbitrate browser, automatic, and parking commands."""
from __future__ import annotations

from dataclasses import asdict, dataclass
from concurrent.futures import CancelledError, Future
import logging
import math
from pathlib import Path
from threading import Event, RLock, Thread
from time import monotonic

from ..I2C_Driver.I2C_Devices.Jetson_Gimbal_Controller_Driver import GimbalAxis
from ..I2C_Driver.I2C_Devices.LED_Controller_Driver import LEDControllerDriver
from ..I2C_Driver.I2C_Handler import I2CTransaction, Jetson_I2C_Handler, Transfer
from .config import Calibration, PITCH_MAX, Settings, YAW_PERIOD, load_calibration, save_calibration
from .simulation import SimulatedBus, SimulatedCamera, SimulationState
from .tracking import Histories, TargetTracker, clamp_angle, scene_in_gimbal, shortest_angle
from .vision import Frame, Pose, ZedCamera, encode_preview

log = logging.getLogger(__name__)
AXES = ("pitch", "yaw")
MOTION_KEYS = {(axis, "gimbal target") for axis in AXES}


@dataclass(frozen=True, slots=True)
class Motion:
    epoch: int
    reason: str
    angle: float
    requested_at: float


@dataclass(slots=True)
class AxisState:
    driver: GimbalAxis
    ready: bool = False
    angle: float | None = None
    timestamp: float = float("-inf")
    target: float | None = None
    error: str | None = None
    write_error: str | None = None
    reconcile: bool = False
    pending: Motion | None = None
    executing: Motion | None = None
    park_attempts: int = 0
    park_done: bool = False
    failure_since: float | None = None

    def succeeded(self) -> None:
        self.ready = True
        self.failure_since = None
        self.error = None

    def failed(self, now: float, error: Exception) -> None:
        if self.ready:
            self.park_attempts = 0
            self.park_done = False
        self.ready = False
        if self.failure_since is None:
            self.failure_since = now
        self.error = str(error)

    def controllable(self, now: float, grace_s: float) -> bool:
        return self.angle is not None and (self.failure_since is None or now - self.failure_since < grace_s)

    def usable(self, now: float, stale_s: float, grace_s: float) -> bool:
        return self.controllable(now, grace_s) and now - self.timestamp <= stale_s and not self.reconcile

    def snapshot(self, now: float, stale_s: float, grace_s: float) -> dict:
        return {"connected": self.ready, "angle": self.angle,
                "stale": self.angle is None or now - self.timestamp > stale_s,
                "controls_enabled": self.controllable(now, grace_s),
                "target": self.target, "error": self.write_error or self.error, "busy": self.reconcile}


@dataclass(slots=True)
class LEDConnection:
    initialized: bool
    failure_since: float | None = None
    error: str | None = None

    def failed(self, now: float, error: Exception) -> None:
        if self.failure_since is None:
            self.failure_since = now
        self.error = str(error)

    def succeeded(self) -> None:
        self.failure_since = None
        self.error = None

    def controllable(self, now: float, grace_s: float) -> bool:
        return self.initialized and (self.failure_since is None or now - self.failure_since < grace_s)

    def snapshot(self, now: float, grace_s: float) -> dict:
        return {"connected": self.initialized and self.failure_since is None,
                "waiting": not self.initialized and self.failure_since is None,
                "controls_enabled": self.controllable(now, grace_s), "error": self.error}


class Demo:
    def __init__(self, settings: Settings):
        self.settings = settings
        self.lock = RLock()
        self.stop = Event()
        self.changed = Event()
        self.faults = SimulationState()
        if settings.testing and settings.sim_fault:
            self.faults.set_fault(settings.sim_fault)
        try:
            self.calibration, self.saved_model = load_calibration(settings.state_path)
        except (ValueError, OSError, KeyError, TypeError, AttributeError) as error:
            log.warning("Ignoring unreadable calibration: %s", error)
            self.calibration, self.saved_model = Calibration(), None
        self.model: Path | None = None
        self.model_name = ""
        self.camera_requested = False
        self.camera_revision = 0
        self.camera_status = "Choose a camera model to start"
        self.camera_thread = Thread(target=self._camera_loop, name="camera", daemon=True)
        self.processor = Thread(target=self._processor_loop, name="processing", daemon=True)
        self.bus = Jetson_I2C_Handler(
            settings.i2c_bus, transport_factory=(lambda: SimulatedBus(settings, self.faults)) if settings.testing else None,
            bus_gap=settings.bus_gap_s,
            i2c_transmitter_timeout=settings.i2c_transmitter_timeout,
        )
        self.axes: dict[str, AxisState] = {}
        self.led_driver = LEDControllerDriver(hardware=not settings.testing)
        self.led_connection = LEDConnection(initialized=settings.testing)
        self.led_epochs = {"percentage": 0, "button": 0}
        self.led_pending: dict[tuple[str, str], Future] = {}
        self.led_errors: dict[str, str | None] = {"percentage": None, "button": None}
        if not settings.testing:
            address = self.led_driver.ADDRESS
            if address in (settings.pitch_address, settings.yaw_address):
                raise ValueError("LED controller address 0x62 conflicts with a gimbal controller")
            self.bus.register_device("led", address, min_gap=settings.device_gap_s)
            self.bus.register_poll("led", "readback", .25, self._poll_led)
        self.configuration_error = None
        try:
            registers = settings.registers()
        except (ValueError, OSError, ImportError) as error:
            self.configuration_error = str(error)
            log.warning("I2C motion unavailable: %s", error)
        else:
            for name, address in (("pitch", settings.pitch_address), ("yaw", settings.yaw_address)):
                driver = GimbalAxis(name, address, registers)
                if self.bus.register_device(name, address, min_gap=settings.device_gap_s):
                    self.axes[name] = AxisState(driver)
                    self.bus.register_poll(name, "current angle", settings.poll_s,
                                           lambda transfer, axis=name: self._poll_axis(axis, transfer))
        self.connected = False
        self.configured = False
        self.mode = "manual"
        self.pending_mode: str | None = None
        self.epoch = 0
        self.idle = True
        self.target_tracker = TargetTracker(settings)
        self.target_id: int | None = None
        self.target_status = "Manual"
        self.latest_detection: Frame | None = None
        self.latest_preview: Frame | None = None
        self.image: bytes | None = None
        self.image_sequence = 0
        self.scene: dict = {"balls": [], "people": [], "flights": [], "active": []}
        self.scene_pose: Pose | None = None
        self.pose_live = False
        self.camera_fps: float | None = None
        self.camera_fps_received = float("-inf")

    def start(self) -> None:
        self.bus.startDriverThread()
        self.camera_thread.start()
        self.processor.start()

    def close(self) -> None:
        self.set_connected(False)
        # Give promptly available axes a short opportunity to park before stopping their owner.
        deadline = monotonic() + .45
        while monotonic() < deadline:
            with self.lock:
                pending = any(axis.ready and not axis.park_done for axis in self.axes.values())
                pending = pending or any(not request.done() for request in self.led_pending.values())
            if not pending or self.stop.wait(.015):
                break
        self.stop.set()
        self.changed.set()
        for thread in (self.processor, self.camera_thread):
            thread.join(2)
            if thread.is_alive():
                log.error("%s did not return during shutdown", thread.name)
        try:
            self.bus.close()
        except TimeoutError as error:
            log.error("%s", error)

    def setup_info(self) -> dict:
        with self.lock:
            return {"testing": self.settings.testing, "models": list(self.settings.models()),
                    "saved_model": self.saved_model, "calibration": asdict(self.calibration),
                    "display_fps": self.settings.display_fps, "pitch_max": PITCH_MAX,
                    "yaw_period": YAW_PERIOD}

    def configure(self, model: str | None, offsets: dict) -> None:
        calibration = Calibration.parse(offsets)
        models = self.settings.models()
        if model is not None and (not isinstance(model, str) or model not in models):
            raise ValueError("Choose an available ONNX model")
        if self.settings.testing and model is None:
            model = next(iter(models))
        save_calibration(self.settings.state_path, calibration, model or "")
        with self.lock:
            changed = (model or "") != self.model_name or (model is not None and not self.camera_requested)
            self.calibration, self.saved_model = calibration, model
            self.configured = True
            if changed:
                self.camera_fps = None
                self.camera_fps_received = float("-inf")
                self.model_name = model or ""
                self.model = models[model] if model is not None else None
                self.camera_requested = model is not None
                self.camera_revision += 1
                self.latest_detection = None
                self.latest_preview = None
                self.image = None
                self.scene = {"balls": [], "people": [], "flights": [], "active": []}
                self.scene_pose = None
                self.pose_live = False
                self.image_sequence += 1
                self.camera_status = "Opening camera" if model is not None else "Camera model not selected"
            self._invalidate_motion()
            self.target_tracker.reset()
            self.target_id = None
            self.changed.set()

    def set_connected(self, connected: bool) -> None:
        with self.lock:
            was_connected = self.connected
            self.connected = connected
            self.configured = False
            self.mode = "manual"
            self.pending_mode = None
            self.idle = not connected
            self._invalidate_motion()
            self.target_tracker.reset()
            self.target_id = None
            self.target_status = "Manual" if connected else "Parking"
            if not connected:
                for controller in self.led_epochs:
                    self._queue_led(controller, "arm", False)
            if was_connected and not connected:
                self.camera_fps = None
                self.camera_fps_received = float("-inf")
                self.camera_requested = False
                self.camera_revision += 1
                self.latest_detection = self.latest_preview = None
                self.image = None
                self.image_sequence += 1
                self.pose_live = False
                self.camera_status = "Choose a camera model to start"
                self.changed.set()

    def update_calibration(self, offsets: dict) -> dict:
        calibration = Calibration.parse(offsets)
        with self.lock:
            save_calibration(self.settings.state_path, calibration, self.saved_model or "")
            self.calibration = calibration
            self._invalidate_motion()
            self.target_tracker.reset()
            self.target_id = None
            self.changed.set()
            return asdict(calibration)

    def control_led(self, controller: str, operation: str, value=None) -> None:
        with self.lock:
            if not self.connected:
                raise ValueError("Connect to the dashboard to control LEDs")
            if controller not in self.led_epochs:
                raise ValueError("Unknown LED controller")
            if not self.led_connection.controllable(monotonic(), self.settings.i2c_failure_grace_s):
                raise ValueError("LED controller is offline or waiting for its first readback")
            arm = self.led_pending.get((controller, "arm"))
            if arm is not None and not arm.done():
                raise ValueError("Wait for the LED arm switch to finish updating")
            if operation == "arm":
                if type(value) is not bool:
                    raise ValueError("LED arm state must be on or off")
            else:
                if not self.led_driver.snapshot()[controller]["armed"]:
                    raise ValueError("Arm this LED controller first")
                if controller == "percentage" and operation == "percentage":
                    if type(value) not in (int, float) or not math.isfinite(value) or not 0 <= value <= 30:
                        raise ValueError("LED percentage must be between 0 and 30")
                elif controller == "button" and operation == "activate":
                    pending = self.led_pending.get((controller, operation))
                    if pending is not None and not pending.done():
                        raise ValueError("Wait before activating the LED controller again")
                else:
                    raise ValueError("Unknown LED operation")
            self._queue_led(controller, operation, value)

    def _queue_led(self, controller: str, operation: str, value) -> None:
        if operation == "arm":
            self.led_epochs[controller] += 1
            for key, request in self.led_pending.items():
                if key[0] == controller:
                    request.cancel()
            self.bus.cancel_pending({(f"led_{controller}", "arm"), (f"led_{controller}", "percentage")})
        epoch = self.led_epochs[controller]

        def apply(transfer: Transfer) -> None:
            with self.lock:
                if epoch != self.led_epochs[controller]:
                    return
                disconnect_disarm = not self.connected and operation == "arm" and value is False
                if not disconnect_disarm:
                    if not self.connected:
                        return
                    if not self.led_connection.controllable(monotonic(), self.settings.i2c_failure_grace_s):
                        raise ValueError("LED controller went offline before the command ran")
            transfer = self._led_transfer(transfer)
            if operation == "arm":
                self.led_driver.set_armed(transfer, controller, value)
            elif operation == "percentage":
                self.led_driver.set_percentage(transfer, value)
            else:
                self.led_driver.activate(transfer)

        def completed(request: Future) -> None:
            try:
                request.result()
            except CancelledError:
                return
            except Exception as error:
                message = f"LED command failed: {error}"
                log.warning("%s", message)
            else:
                message = None
            with self.lock:
                if epoch == self.led_epochs[controller]:
                    self.led_errors[controller] = message

        key = None if operation == "activate" else (f"led_{controller}", operation)
        request = self.bus.submit(apply, replace_key=key)
        self.led_pending[(controller, operation)] = request
        request.add_done_callback(completed)

    def _led_snapshot(self) -> dict:
        controllers = self.led_driver.snapshot()
        for name, state in controllers.items():
            arm = self.led_pending.get((name, "arm"))
            state["arm_pending"] = arm is not None and not arm.done()
            state["pending"] = any(key[0] == name and not request.done() for key, request in self.led_pending.items())
            state["error"] = self.led_errors[name]
        return controllers

    def _led_transfer(self, transfer: Transfer) -> Transfer:
        def observed(transaction: I2CTransaction) -> bytes:
            try:
                response = transfer(transaction)
                if transaction.registerAddress == self.led_driver.READY and not response[0] & 1:
                    raise OSError("LED controller reported not ready")
            except OSError as error:
                with self.lock:
                    self.led_connection.failed(monotonic(), error)
                raise
            with self.lock:
                self.led_connection.succeeded()
            return response

        return observed

    def _poll_led(self, transfer: Transfer) -> None:
        try:
            self.led_driver.poll(self._led_transfer(transfer))
        except (OSError, ValueError) as error:
            with self.lock:
                self.led_connection.failed(monotonic(), error)
            raise
        with self.lock:
            self.led_connection.initialized = True
            self.led_connection.succeeded()

    def change_mode(self, mode: str) -> None:
        if mode not in ("manual", "automatic"):
            raise ValueError("Unknown operating mode")
        with self.lock:
            if not self.connected or not self.configured:
                raise ValueError("Complete camera and mount setup first")
            if mode == self.mode and self.pending_mode is None:
                return
            self._invalidate_motion()
            self.pending_mode = mode
            self.target_tracker.reset()
            self.target_id = None
            self._finish_transition()

    def _finish_transition(self) -> None:
        if self.pending_mode is not None and all(axis.executing is None for axis in self.axes.values()):
            self.mode = self.pending_mode
            self.pending_mode = None
            self.idle = self.mode == "automatic"
            self.target_status = "Searching for a ball" if self.idle else "Manual"

    def _invalidate_motion(self) -> None:
        self.epoch += 1
        self.bus.cancel_pending(MOTION_KEYS)
        for state in self.axes.values():
            state.pending = None
            state.park_done = False
            state.park_attempts = 0

    def manual(self, axis: str, *, angle: float | None = None, step: int | None = None) -> None:
        with self.lock:
            if not (self.connected and self.configured and self.mode == "manual" and self.pending_mode is None):
                raise ValueError("Manual gimbal movement is unavailable")
            state = self.axes.get(axis)
            if state is None:
                raise ValueError("Controller is unconfigured")
            now = monotonic()
            if not state.controllable(now, self.settings.i2c_failure_grace_s):
                raise ValueError(f"{axis.title()} controller is unavailable")
            if step is not None:
                if type(step) is not int or step not in (-1, 1):
                    raise ValueError("Invalid step direction")
                if state.pending is not None or state.executing is not None:
                    raise ValueError("Wait for the current command before nudging again")
                sign = 1 if axis == "pitch" else self.settings.yaw_right_sign
                if sign is None:
                    raise ValueError("Configure the firmware yaw direction for directional movement")
                base = state.angle if now - state.timestamp <= self.settings.stale_s else state.target
                if base is None:
                    raise ValueError(f"Waiting for {axis} position or target readback")
                self._queue_motion(axis, clamp_angle(axis, base + sign * step * self.settings.nudge_rad), "nudge")
                return
            if type(angle) not in (int, float) or not math.isfinite(angle):
                raise ValueError("Enter a finite angle in radians")
            limit = PITCH_MAX if axis == "pitch" else YAW_PERIOD
            if not 0 <= angle <= limit:
                raise ValueError(f"{axis.title()} angle must be within 0–{limit:.5f} rad")
            if any(motion is not None and motion.reason == "nudge" for motion in (state.pending, state.executing)):
                raise ValueError("Wait for the current nudge")
            self._queue_motion(axis, clamp_angle(axis, angle), "manual")

    def _axis_transfer(self, name: str, transfer: Transfer) -> Transfer:
        """Observe every bus transaction for this controller, including commands."""
        def observed(transaction: I2CTransaction) -> bytes:
            try:
                response = transfer(transaction)
            except Exception as error:
                with self.lock:
                    self.axes[name].failed(monotonic(), error)
                raise
            with self.lock:
                self.axes[name].succeeded()
            return response

        return observed

    def _poll_axis(self, name: str, transfer: Transfer) -> None:
        state = self.axes[name]
        transfer = self._axis_transfer(name, transfer)
        try:
            if not state.ready and not state.driver.read_ready(transfer):
                raise OSError("Controller reported not ready")
            angle = state.driver.read_current(transfer)
            when = monotonic()
            limit = PITCH_MAX if name == "pitch" else YAW_PERIOD
            if not -.0001 <= angle <= limit + .0001:
                raise ValueError("Angle response is outside the documented range")
            recovered_target = state.driver.read_target(transfer) if state.reconcile else None
            if recovered_target is not None and not -.0001 <= recovered_target <= limit + .0001:
                raise ValueError("Target readback is outside the documented range")
        except Exception as error:
            with self.lock:
                state.failed(monotonic(), error)
            raise
        with self.lock:
            state.angle = clamp_angle(name, angle)
            state.timestamp = when
            state.succeeded()
            if recovered_target is not None:
                state.target = clamp_angle(name, recovered_target)
                state.reconcile = False
                state.write_error = None
                log.info("I2C %s target reconciled at %.3f rad", name, state.target)

    def _queue_motion(self, axis: str, angle: float, reason: str) -> None:
        state = self.axes[axis]
        motion = Motion(self.epoch, reason, angle, monotonic())
        self.bus.submit(lambda transfer: self._dispatch(axis, motion, transfer),
                        replace_key=(axis, "gimbal target"))
        state.pending = motion

    def _dispatch(self, axis: str, motion: Motion, transfer: Transfer) -> None:
        with self.lock:
            state = self.axes[axis]
            now = monotonic()
            if state.pending is not motion:
                return
            state.pending = None
            if (motion.epoch != self.epoch or not state.controllable(now, self.settings.i2c_failure_grace_s)
                    or now - motion.requested_at > self.settings.stale_s):
                return
            state.executing = motion
            if motion.reason == "park":
                state.park_attempts += 1
        try:
            state.driver.write_target(self._axis_transfer(axis, transfer), motion.angle)
        except Exception as error:
            with self.lock:
                state.failed(monotonic(), error)
                state.reconcile = True
                state.target = None
                message = f"Target write uncertain: {error}"
                if state.write_error != message:
                    log.warning("I2C %s: %s", axis, message)
                state.write_error = message
        else:
            with self.lock:
                state.target = motion.angle
                state.write_error = None
                state.reconcile = False
                if motion.epoch == self.epoch and motion.reason == "park":
                    state.park_done = True
        finally:
            with self.lock:
                state.executing = None
                self._finish_transition()

    def _control(self, frame: Frame | None, now: float) -> None:
        with self.lock:
            if self.pending_mode is not None or self.bus.health(self.settings.blocked_s):
                return
            park = not self.connected
            if self.connected and self.mode == "automatic":
                target = self.target_tracker.select(frame, now)
                self.target_id = self.target_tracker.target.id if self.target_tracker.target else None
                if target is None:
                    obsolete = set()
                    for name, state in self.axes.items():
                        if state.pending is not None and state.pending.reason == "auto":
                            obsolete.add((name, "gimbal target"))
                            state.pending = None
                    self.bus.cancel_pending(obsolete)
                    park = self.target_tracker.target is None
                    self.target_status = "Parking · no ball detected" if park else "Waiting for ball"
                else:
                    self.target_status = f"Tracking ball {target.id}" if target.id >= 0 else "Tracking ball"
                if park != self.idle:
                    self._invalidate_motion()
                    self.idle = park
                if target is not None:
                    self._aim(target, now)
            if park:
                self._park(now)

    def _aim(self, target, now: float) -> None:
        if self.settings.yaw_right_sign is None:
            self.target_status = "Configure firmware yaw direction for automatic tracking"
            return
        if not all(self.axes.get(name) and self.axes[name].usable(
                now, self.settings.stale_s, self.settings.i2c_failure_grace_s) for name in AXES):
            self.target_status = "Waiting for both controllers"
            return
        requested = self.target_tracker.corrections(target, self.calibration, self.axes["pitch"].angle,
                                                     self.axes["yaw"].angle, now, self.settings.yaw_right_sign)
        for name, angle in requested.items():
            state = self.axes[name]
            if state.pending is not None and state.pending.reason != "auto":
                continue
            previous = state.pending.angle if state.pending else state.target
            if previous is not None:
                delta = abs(shortest_angle(angle, previous)) if name == "yaw" else abs(angle - previous)
                if delta < self.settings.ball_deadband_rad / 2:
                    continue
            self._queue_motion(name, angle, "auto")

    def _park(self, now: float) -> None:
        for name, state in self.axes.items():
            if (not state.controllable(now, self.settings.i2c_failure_grace_s)
                    or state.executing or state.pending or state.park_done):
                continue
            if state.target is not None and abs(shortest_angle(state.target, 0)) < 1e-6:
                state.park_done = True
            elif state.park_attempts < 2:
                self._queue_motion(name, 0.0, "park")

    def _camera_loop(self) -> None:
        camera = None
        revision = -1
        source = 0
        preview_at = 0.0
        retry_at = 0.0
        missed_since: float | None = None
        try:
            while not self.stop.is_set():
                with self.lock:
                    requested, model, desired = self.camera_requested, self.model, self.camera_revision
                if desired != revision:
                    if camera is not None:
                        camera.close()
                    camera = None
                    revision = desired
                    retry_at = 0.0
                if not requested or monotonic() < retry_at:
                    self.stop.wait(.05)
                    continue
                if camera is None:
                    try:
                        camera = (SimulatedCamera(self.faults) if self.settings.testing
                                  else ZedCamera(model, self.settings.confidence, self.settings.camera_fps))
                        source += 1
                        missed_since = None
                    except Exception as error:
                        self._camera_fault(revision, error)
                        retry_at = monotonic() + 2
                        continue
                now = monotonic()
                try:
                    preview = now >= preview_at
                    frame = camera.grab(preview, source)
                    if frame is None:
                        missed_since = now if missed_since is None else missed_since
                        if now - missed_since > 1:
                            raise OSError("ZED frames unavailable")
                        self.stop.wait(.01)
                        continue
                    missed_since = None
                    if preview:
                        preview_at = monotonic() + 1 / self.settings.display_fps
                    with self.lock:
                        if revision != self.camera_revision:
                            continue
                        self.camera_fps = frame.camera_fps
                        self.camera_fps_received = frame.received
                        if frame.detection_ready:
                            self.latest_detection = frame
                        if frame.image is not None:
                            self.latest_preview = frame
                        self.camera_status = "Live" if self.settings.testing or frame.pose is not None else "Live · waiting for world pose"
                    self.changed.set()
                except Exception as error:
                    self._camera_fault(revision, error)
                    camera.close()
                    camera = None
                    retry_at = monotonic() + 2
                if self.settings.testing:
                    self.stop.wait(max(0.0, 1/50 - (monotonic() - now)))
        finally:
            if camera is not None:
                camera.close()

    def _camera_fault(self, revision: int, error: Exception) -> None:
        with self.lock:
            if revision == self.camera_revision:
                self.camera_fps = None
                self.camera_fps_received = float("-inf")
                message = f"Camera unavailable · {error}"
                if self.camera_status != message:
                    log.warning("%s", message)
                self.camera_status = message
                self.latest_detection = None
                self.latest_preview = None
                self.image = None
                self.image_sequence += 1
                self.pose_live = False

    def _processor_loop(self) -> None:
        histories = Histories()
        last_frame = None
        last_preview = None
        revision = -1
        fit_at = control_at = publish_at = 0.0
        while not self.stop.is_set():
            self.changed.wait(.01)
            self.changed.clear()
            now = monotonic()
            with self.lock:
                frame, preview, selected_revision = self.latest_detection, self.latest_preview, self.camera_revision
            if selected_revision != revision:
                histories = Histories()
                last_frame = last_preview = None
                revision = selected_revision
            if frame is not None and frame is not last_frame:
                histories.ingest(frame)
                last_frame = frame
            if now >= control_at:
                try:
                    self._control(frame, now)
                except RuntimeError as error:
                    log.warning("Control could not submit motion: %s", error)
                control_at = now + 1 / self.settings.control_hz
            if now >= fit_at:
                histories.fit()
                fit_at = now + 1 / self.settings.fit_hz
            if now < publish_at:
                continue
            publish_at = now + 1 / self.settings.display_fps
            pose_live = frame is not None and frame.pose is not None and now - frame.received <= self.settings.stale_s
            scene = histories.snapshot(live=pose_live)
            jpeg = None
            if preview is not None and preview is not last_preview:
                last_preview = preview
                paths = histories.paths() if pose_live and frame.source == preview.source and abs(frame.time - preview.time) < .12 else {}
                try:
                    jpeg = encode_preview(preview, self.target_id, paths)
                except (OSError, ValueError, TypeError) as error:
                    log.warning("Preview encoding failed: %s", error)
            with self.lock:
                if revision == self.camera_revision:
                    self.scene, self.pose_live = scene, pose_live
                    self.scene_pose = histories.pose
                    if jpeg is not None and self.latest_preview is not None:
                        self.image = jpeg
                        self.image_sequence += 1

    def preview(self) -> tuple[dict, bytes | None]:
        with self.lock:
            now = monotonic()
            return ({
                "mode": self.mode, "transition": self.pending_mode, "camera": self.camera_status,
                "target_status": self.target_status, "target": self.target_id, "pose": self.pose_live,
                "axes": {name: self.axes[name].snapshot(
                         now, self.settings.stale_s, self.settings.i2c_failure_grace_s) if name in self.axes
                         else {"connected": False, "stale": True, "angle": None, "target": None,
                               "controls_enabled": False, "error": self.configuration_error} for name in AXES},
                "warning": self.configuration_error or self.bus.health(self.settings.blocked_s),
                "leds": self._led_snapshot(),
                "led_connection": self.led_connection.snapshot(now, self.settings.i2c_failure_grace_s),
                "fps": {"camera": self.camera_fps if now - self.camera_fps_received <= 1 else None},
                "scene": scene_in_gimbal(self.scene, self.calibration, self.scene_pose),
                "image_sequence": self.image_sequence,
            }, self.image)
