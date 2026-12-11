"""Find and reset the Linux CP2112 behind a configured I2C bus."""
from fcntl import ioctl
from pathlib import Path


class CP2112:
    # Linux HIDIOCSFEATURE(2) on Jetson: _IOWR('H', 0x06, 2).
    _SET_FEATURE = 0xC0024806
    _RESET_REPORT = b"\x01\x01"  # AN495: Reset Device, with USB re-enumeration.

    def __init__(self, bus_number: int, sysfs: Path = Path("/sys"), dev: Path = Path("/dev")):
        self._number = bus_number
        self._adapters = sysfs / "bus/i2c/devices"
        self._dev = dev
        self._interface: Path | None = None
        self._reset_hid: Path | None = None

    @staticmethod
    def _is_cp2112(hid: Path) -> bool:
        return (hid / "driver").resolve().name in ("cp2112", "hid-cp2112")

    def bus_number(self) -> int:
        if self._interface is None:
            adapter = self._adapters / f"i2c-{self._number}"
            if adapter.exists():
                hid = adapter.resolve().parent
                if self._is_cp2112(hid):
                    self._interface = hid.parent
            return self._number

        adapters = [adapter for adapter in self._interface.glob("*/i2c-*")
                    if adapter.parent != self._reset_hid and self._is_cp2112(adapter.parent)]
        if len(adapters) != 1:
            raise OSError("Waiting for the CP2112 I2C adapter on its original USB interface")
        return int(adapters[0].name.removeprefix("i2c-"))

    def reset(self) -> bool:
        number = self.bus_number()
        if self._interface is None:
            return False
        hid = (self._adapters / f"i2c-{number}").resolve().parent
        if hid.parent != self._interface or not self._is_cp2112(hid):
            raise OSError("CP2112 I2C adapter changed before reset")
        nodes = list(hid.glob("hidraw/hidraw*"))
        if len(nodes) != 1:
            raise OSError("No unique hidraw node for the configured CP2112")
        with (self._dev / nodes[0].name).open("r+b", buffering=0) as device:
            ioctl(device, self._SET_FEATURE, self._RESET_REPORT)
        self._reset_hid = hid
        return True
