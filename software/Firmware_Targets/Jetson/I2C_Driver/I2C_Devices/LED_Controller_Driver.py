"""Wire protocol and cached readback for both outputs of the LED controller."""
from threading import Lock
import math
from struct import pack, unpack

from ..I2C_Handler import I2CTransaction, Transfer


class LEDControllerDriver:
    ADDRESS = 0x62
    READY = 0x00
    ARM = {"percentage": 0x10, "button": 0x1D}
    PERCENT_TARGET = 0x11
    BUTTON_PRESS = 0x1E

    def __init__(self, *, hardware: bool = False):
        self._lock = Lock()
        self._hardware = hardware
        self._ready = not hardware
        self._armed = {"percentage": False, "button": False}
        self._percentage = 0.0
        self._activations = 0

    def _read(self, transfer: Transfer, register: int, size: int = 1) -> bytes:
        return transfer(I2CTransaction(self.ADDRESS, register, readCount=size))

    def _write(self, transfer: Transfer, register: int, value: bytes) -> None:
        transfer(I2CTransaction(self.ADDRESS, register, value))

    def _require_ready(self) -> None:
        if not self._ready:
            raise ValueError("LED controller is not ready")

    def poll(self, transfer: Transfer) -> None:
        """Read both outputs on the worker before publishing their state."""
        if not self._hardware:
            return
        try:
            if not self._read(transfer, self.READY)[0] & 1:
                raise OSError("LED controller reported not ready")
            armed = {name: bool(self._read(transfer, register)[0] & 1)
                     for name, register in self.ARM.items()}
            percentage, = unpack("<f", self._read(transfer, self.PERCENT_TARGET, 4))
            if not math.isfinite(percentage) or not 0 <= percentage <= 20:
                raise ValueError("LED percentage readback is outside 0–20%")
        except (OSError, ValueError):
            with self._lock:
                self._ready = False
            raise
        with self._lock:
            self._ready = True
            self._armed = armed
            self._percentage = percentage

    def set_armed(self, transfer: Transfer, controller: str, armed: bool) -> None:
        if controller not in self.ARM or type(armed) is not bool:
            raise ValueError("Invalid LED arm command")
        if armed:
            with self._lock:
                self._require_ready()
        if self._hardware:
            register = self.ARM[controller]
            self._write(transfer, register, bytes([int(armed)]))
            reported = bool(self._read(transfer, register)[0] & 1)
            with self._lock:
                self._armed[controller] = reported
            if reported != armed:
                raise OSError(f"LED {controller} arm readback did not match the command")
            return
        with self._lock:
            self._armed[controller] = armed

    def set_percentage(self, transfer: Transfer, percentage: float) -> None:
        if type(percentage) not in (int, float) or not math.isfinite(percentage) or not 0 <= percentage <= 20:
            raise ValueError("LED percentage must be between 0 and 20")
        with self._lock:
            self._require_ready()
            if not self._armed["percentage"]:
                raise ValueError("Arm the percentage controller first")
        if self._hardware:
            self._write(transfer, self.PERCENT_TARGET, pack("<f", percentage))
            return  # The next poll reports the actual register value.
        with self._lock:
            self._percentage = float(percentage)

    def activate(self, transfer: Transfer) -> None:
        with self._lock:
            self._require_ready()
            if not self._armed["button"]:
                raise ValueError("Arm the button controller first")
        if self._hardware:
            self._write(transfer, self.BUTTON_PRESS, b"\x01")
        with self._lock:
            self._activations += 1

    def snapshot(self) -> dict:
        with self._lock:
            return {
                "percentage": {"armed": self._armed["percentage"], "percentage": self._percentage},
                "button": {"armed": self._armed["button"], "activations": self._activations},
            }
