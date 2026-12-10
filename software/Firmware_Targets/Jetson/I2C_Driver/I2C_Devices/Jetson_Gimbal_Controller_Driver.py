"""Wire protocol shared by the separate pitch and yaw I2C controllers."""
from collections.abc import Mapping
from dataclasses import dataclass
import math
from struct import pack, unpack

from ..I2C_Handler import I2CTransaction, Transfer


@dataclass(frozen=True, slots=True)
class GimbalAxis:
    name: str
    address: int
    registers: Mapping[str, int]

    def read_ready(self, transfer: Transfer) -> bool:
        value = transfer(I2CTransaction(self.address, self.registers["READY"], readCount=1))[0]
        if value not in (0, 1):
            raise ValueError("Invalid READY response")
        return value == 1

    def read_current(self, transfer: Transfer) -> float:
        return self._read_angle(transfer, "CURRENT_ANGLE")

    def read_target(self, transfer: Transfer) -> float:
        return self._read_angle(transfer, "TARGET_ANGLE")

    def write_target(self, transfer: Transfer, radians: float) -> None:
        if not math.isfinite(radians):
            raise ValueError("Angle must be finite")
        transfer(I2CTransaction(self.address, self.registers["TARGET_ANGLE"], pack("<f", radians)))

    def _read_angle(self, transfer: Transfer, key: str) -> float:
        response = transfer(I2CTransaction(self.address, self.registers[key], readCount=4))
        angle = unpack("<f", response)[0]
        if not math.isfinite(angle):
            raise ValueError("Controller returned a non-finite angle")
        return angle
