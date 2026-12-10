"""In-memory LED controller stubs. Replace the three command bodies with hardware I/O.

The demo calls commands on its shared I2C worker. The transfer argument is the
worker's transaction function, ready for use when the firmware protocol exists.
These stubs never send physical bus transactions.
"""
from threading import Lock
import math

from ..I2C_Handler import Transfer


class LEDControllerDriver:
    def __init__(self):
        self._lock = Lock()
        self._armed = {"percentage": False, "button": False}
        self._percentage = 0.0
        self._activations = 0

    def set_armed(self, transfer: Transfer, controller: str, armed: bool) -> None:
        if controller not in self._armed or type(armed) is not bool:
            raise ValueError("Invalid LED arm command")
        with self._lock:
            self._armed[controller] = armed

    def set_percentage(self, transfer: Transfer, percentage: float) -> None:
        if type(percentage) not in (int, float) or not math.isfinite(percentage) or not 0 <= percentage <= 20:
            raise ValueError("LED percentage must be between 0 and 20")
        with self._lock:
            if not self._armed["percentage"]:
                raise ValueError("Arm the percentage controller first")
            self._percentage = float(percentage)

    def activate(self, transfer: Transfer) -> None:
        with self._lock:
            if not self._armed["button"]:
                raise ValueError("Arm the button controller first")
            self._activations += 1

    def snapshot(self) -> dict:
        with self._lock:
            return {
                "percentage": {"armed": self._armed["percentage"], "percentage": self._percentage},
                "button": {"armed": self._armed["button"], "activations": self._activations},
            }
