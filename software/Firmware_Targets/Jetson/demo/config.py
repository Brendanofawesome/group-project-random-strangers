"""Validated demo settings and local calibration persistence."""
from __future__ import annotations

from dataclasses import asdict, dataclass
import json
import math
import os
from pathlib import Path
from tempfile import NamedTemporaryFile
from typing import Any, Mapping

from dotenv import dotenv_values

DEMO_DIR = Path(__file__).resolve().parent
PITCH_MAX = 2 * math.pi
YAW_PERIOD = math.tau
REGISTER_NAMES = ("READY", "CURRENT_ANGLE", "TARGET_ANGLE")
SIM_MODEL = "Simulated scene"


@dataclass(frozen=True, slots=True)
class Calibration:
    x: float = 0
    y: float = 0
    z: float = 0
    pitch: float = 0
    yaw: float = 0
    roll: float = 0

    @classmethod
    def parse(cls, source: Any) -> Calibration:
        if not isinstance(source, dict) or set(source) != set(asdict(cls())):
            raise ValueError("Enter all six camera offsets")
        result = {}
        for name, value in source.items():
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError(f"Enter a finite {name} offset")
            if name in ("pitch", "yaw", "roll") and abs(value) > 360:
                raise ValueError(f"{name.title()} offset must be between −360° and 360°")
            result[name] = float(value)
        return cls(**result)


@dataclass(frozen=True, slots=True)
class Settings:
    testing: bool
    password: str
    bind: str = "127.0.0.1"
    port: int = 8000
    public_origin: str | None = None
    model_dir: Path = DEMO_DIR / "models"
    state_path: Path = DEMO_DIR / "data" / "calibration.json"
    i2c_bus: int = 1
    yaw_address: int = 0x54
    pitch_address: int = 0x55
    register_header: Path | None = None
    register_values: tuple[int, ...] = ()
    yaw_right_sign: int | None = None
    display_fps: float = 20
    camera_fps: int = 60
    confidence: float = 25
    fit_hz: float = 30
    control_hz: float = 30
    poll_s: float = 0.04
    bus_gap_s: float = 0.004
    device_gap_s: float = 0.008
    stale_s: float = 0.35
    i2c_failure_grace_s: float = 2.0
    i2c_transmitter_timeout: float = 10.0
    blocked_s: float = 0.75
    lost_target_s: float = 0.22
    control_smoothing: float = 0.45
    ball_deadband_rad: float = 0.015
    auto_gain: float = 0.65
    auto_rad_per_s: float = 4.0
    nudge_rad: float = 0.10
    sim_fault: str = ""

    @classmethod
    def load(cls, testing: bool, env_file: Path) -> Settings:
        values = {**dotenv_values(env_file, interpolate=False), **os.environ}

        def get(name: str, default: str = "") -> str:
            return str(values.get("DEMO_" + name) or default)

        def number(name: str, default: float, minimum: float, maximum: float) -> float:
            value = float(get(name, str(default)))
            if not math.isfinite(value) or not minimum <= value <= maximum:
                raise ValueError(f"DEMO_{name} must be within {minimum}–{maximum}")
            return value

        def path(name: str, default: str = "") -> Path | None:
            value = get(name, default)
            return (env_file.resolve().parent / Path(value).expanduser()).resolve() if value else None

        password = get("PASSWORD")
        if not password:
            raise ValueError("Set DEMO_PASSWORD in the .env file")
        register_values = [get("REG_" + name) for name in REGISTER_NAMES]
        if any(register_values) and not all(register_values):
            raise ValueError("Specify all three DEMO_REG_* values")
        registers = tuple(int(value, 0) for value in register_values if value)
        if any(not 0 <= value <= 255 for value in registers):
            raise ValueError("Controller registers must fit in one byte")
        yaw_sign = int(get("YAW_RIGHT_SIGN", "0"))
        if yaw_sign not in (-1, 0, 1):
            raise ValueError("DEMO_YAW_RIGHT_SIGN must be +1 or -1 when provided")
        camera_fps = int(get("CAMERA_FPS", "60"))
        if camera_fps not in (15, 30, 60, 100):
            raise ValueError("DEMO_CAMERA_FPS must be 15, 30, 60 or 100 for ZED 2i VGA")
        yaw_address = int(get("YAW_ADDRESS", "0x54"), 0)
        pitch_address = int(get("PITCH_ADDRESS", "0x55"), 0)
        if len({yaw_address, pitch_address}) != 2 or any(not 8 <= address <= 119 for address in (yaw_address, pitch_address)):
            raise ValueError("Set two distinct nonreserved 7-bit I2C addresses")
        origin = get("PUBLIC_ORIGIN").rstrip("/") or None
        if origin is not None:
            from urllib.parse import urlsplit
            parsed = urlsplit(origin)
            if parsed.scheme not in ("http", "https") or not parsed.hostname or parsed.path or parsed.query or parsed.fragment or parsed.username:
                raise ValueError("DEMO_PUBLIC_ORIGIN must be a browser origin without a path")
        return cls(
            testing=testing, password=password, bind=get("BIND", "127.0.0.1"),
            port=int(number("PORT", 8000, 1, 65535)), public_origin=origin,
            model_dir=path("MODEL_DIR", "models"),
            state_path=path("STATE_PATH", "data/simulation.json" if testing else "data/calibration.json"),
            i2c_bus=int(number("I2C_BUS", 1, 0, 256)), yaw_address=yaw_address, pitch_address=pitch_address,
            register_header=path("REGISTER_HEADER"), register_values=registers,
            yaw_right_sign=1 if testing else yaw_sign or None, camera_fps=camera_fps,
            display_fps=number("DISPLAY_FPS", 20, 1, 60), confidence=number("CONFIDENCE", 25, 1, 100),
            fit_hz=number("FIT_HZ", 30, 1, 60), control_hz=number("CONTROL_HZ", 30, 1, 100),
            poll_s=number("POLL_S", .04, .005, 2), bus_gap_s=number("BUS_GAP_S", .004, 0, 1),
            device_gap_s=number("DEVICE_GAP_S", .008, 0, 1), stale_s=number("STALE_S", .35, .03, 10),
            i2c_failure_grace_s=number("I2C_FAILURE_GRACE_S", 2.0, 0, 60),
            i2c_transmitter_timeout=number("I2C_TRANSMITTER_TIMEOUT", 10.0, 0, 3600),
            blocked_s=number("BLOCKED_S", .75, .05, 15), lost_target_s=number("LOST_TARGET_S", .22, .02, 5),
            control_smoothing=number("CONTROL_SMOOTHING", .45, .01, 1),
            ball_deadband_rad=number("BALL_DEADBAND_RAD", .015, .001, .2),
            auto_gain=number("AUTO_GAIN", .65, .01, 1),
            auto_rad_per_s=number("AUTO_RAD_PER_S", 4.0, .05, 30),
            nudge_rad=number("NUDGE_RAD", .10, .01, .75),
            sim_fault=get("SIM_FAULT"),
        )

    def models(self) -> dict[str, Path | None]:
        if self.testing:
            return {SIM_MODEL: None}
        if not self.model_dir.is_dir():
            return {}
        return {file.name: file for file in sorted(self.model_dir.iterdir())
                if file.is_file() and not file.is_symlink() and file.suffix.lower() == ".onnx"}

    def registers(self) -> Mapping[str, int]:
        if self.testing:
            return dict(zip(REGISTER_NAMES, range(3)))
        if self.register_values:
            return dict(zip(REGISTER_NAMES, self.register_values))
        if self.register_header is None:
            raise ValueError("Provide the firmware register header or the three DEMO_REG_* values")
        from ..I2C_Driver.I2C_Devices.address_map_grabber import address_map_grabber

        header = address_map_grabber(self.register_header)
        if any(name not in header or not 0 <= header[name] <= 255 for name in REGISTER_NAMES):
            raise ValueError("Firmware header must define one-byte READY, CURRENT_ANGLE and TARGET_ANGLE")
        return header


def load_calibration(path: Path) -> tuple[Calibration, str | None]:
    if not path.exists():
        return Calibration(), None
    stored = json.loads(path.read_text(encoding="utf-8"))
    return Calibration.parse(stored["offsets"]), stored.get("model")


def save_calibration(path: Path, calibration: Calibration, model: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile("w", dir=path.parent, encoding="utf-8", delete=False) as output:
        temporary = Path(output.name)
        try:
            json.dump({"offsets": asdict(calibration), "model": model}, output, allow_nan=False)
            output.flush()
            os.fsync(output.fileno())
            temporary.replace(path)
        finally:
            temporary.unlink(missing_ok=True)
