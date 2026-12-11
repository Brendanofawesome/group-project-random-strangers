from concurrent.futures import CancelledError
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event, Lock
from time import monotonic, sleep
import os
import unittest
from unittest.mock import Mock, patch

from frozendict import frozendict

from Jetson.I2C_Driver.I2C_Devices.address_map_grabber import address_map_grabber
from Jetson.I2C_Driver.I2C_Handler import I2CResult, I2CTransaction, Jetson_I2C_Handler
from Jetson.I2C_Driver.cp2112 import CP2112
from Jetson.I2C_Driver.I2C_Devices.Jetson_Gimbal_Controller_Driver import GimbalAxis
from Jetson.demo.config import Settings
from Jetson.demo.runtime import AxisState


class AxisHealthTest(unittest.TestCase):
    def test_failure_grace_is_per_device_and_only_success_resets_it(self):
        driver = GimbalAxis("pitch", 0x55, {})
        pitch = AxisState(driver, ready=True, angle=1, timestamp=100)
        yaw = AxisState(GimbalAxis("yaw", 0x54, {}), ready=True, angle=2, timestamp=100)
        pitch.failed(100, OSError("injected"))
        self.assertFalse(pitch.snapshot(100.1, .35, 2)["connected"])
        self.assertTrue(pitch.snapshot(101, .35, 2)["stale"])
        self.assertTrue(pitch.controllable(101.99, 2))
        pitch.failed(101.5, OSError("another failure"))
        self.assertEqual(pitch.failure_since, 100)
        self.assertFalse(pitch.controllable(102, 2))
        self.assertTrue(yaw.controllable(102, 2))
        pitch.succeeded()
        self.assertTrue(pitch.ready)
        self.assertTrue(pitch.controllable(103, 2))
        pitch.failed(103, OSError("new failure streak"))
        self.assertTrue(pitch.controllable(104.9, 2))
        self.assertFalse(pitch.controllable(105, 2))

    def test_no_movement_before_initial_measurement_and_zero_grace_is_immediate(self):
        state = AxisState(GimbalAxis("pitch", 0x55, {}))
        state.failed(100, OSError("initialization failed"))
        self.assertFalse(state.controllable(100.01, 2))
        state.succeeded()
        self.assertFalse(state.controllable(100.02, 2))
        state.angle = 1
        state.failed(100.03, OSError("failed"))
        self.assertFalse(state.controllable(100.03, 0))

    def test_failure_grace_seconds_load_from_env_and_validate(self):
        with TemporaryDirectory() as directory, patch.dict(os.environ, {}, clear=True):
            path = Path(directory) / ".env"
            path.write_text("DEMO_PASSWORD=test\nDEMO_I2C_FAILURE_GRACE_S=1.75\n")
            self.assertEqual(Settings.load(True, path).i2c_failure_grace_s, 1.75)
            path.write_text("DEMO_PASSWORD=test\nDEMO_I2C_FAILURE_GRACE_S=-1\n")
            with self.assertRaises(ValueError):
                Settings.load(True, path)


class ProbeBus:
    def __init__(self):
        self.active = Lock()
        self.overlap = False
        self.calls = []
        self.closed = False

    def transfer(self, address, payload, read_count):
        if not self.active.acquire(blocking=False):
            self.overlap = True
            raise AssertionError("overlapping transfers")
        try:
            self.calls.append((address, payload, monotonic()))
            sleep(.001)
            return b"\x01" * read_count
        finally:
            self.active.release()

    def close(self):
        self.closed = True


class TransmitterRecoveryTest(unittest.TestCase):
    def test_bus_success_cancels_timeout_and_sustained_failure_reopens_transport(self):
        broken, replacement = Mock(), Mock()
        broken.transfer.side_effect = [OSError("pitch failed"), b"\x01", OSError("bus failed")]
        replacement.transfer.return_value = b"\x02"
        factory = Mock(side_effect=[broken, replacement])
        reset = Mock(return_value=True)
        worker = Jetson_I2C_Handler(transport_factory=factory, reset_transmitter=reset,
                                    i2c_transmitter_timeout=.15, max_backoff=.01)
        self.addCleanup(worker.close)
        worker.register_device("pitch", 0x55)
        worker.register_device("yaw", 0x54)
        worker.startDriverThread()

        def read(address):
            return worker.submit(lambda transfer: transfer(I2CTransaction(address, 1, readCount=1)))

        with self.assertRaises(OSError):
            read(0x55).result(.5)
        self.assertEqual(read(0x54).result(.5), b"\x01")
        sleep(.18)
        reset.assert_not_called()
        with self.assertRaises(OSError):
            read(0x55).result(.5)
        reset.assert_not_called()
        deadline = monotonic() + 1
        while not broken.close.called and monotonic() < deadline:
            sleep(.01)
        reset.assert_called_once_with()
        broken.close.assert_called_once_with()
        sleep(.02)
        self.assertEqual(read(0x55).result(.5), b"\x02")
        self.assertEqual(factory.call_count, 2)

    def test_reset_targets_the_selected_bus_and_follows_renumbering(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            adapters = root / "bus/i2c/devices"
            adapters.mkdir(parents=True)
            dev = root / "dev"
            dev.mkdir()

            def add(hid, bus, node):
                (hid / bus).mkdir(parents=True)
                (hid / "hidraw" / node).mkdir(parents=True)
                (hid / "driver").symlink_to(root / "cp2112")
                (adapters / bus).symlink_to(hid / bus)
                (dev / node).touch()

            old_hid = root / "port-1" / "hid-1"
            add(old_hid, "i2c-10", "hidraw2")
            add(root / "port-2" / "hid-2", "i2c-11", "hidraw3")
            bridge = CP2112(10, root, dev)
            with patch("Jetson.I2C_Driver.cp2112.ioctl") as ioctl:
                self.assertTrue(bridge.reset())
                device, request, payload = ioctl.call_args.args
                self.assertEqual((Path(device.name), request, payload),
                                 (dev / "hidraw2", 0xC0024806, b"\x01\x01"))
            with self.assertRaises(OSError):
                bridge.bus_number()
            add(old_hid.parent / "hid-3", "i2c-12", "hidraw4")
            self.assertEqual(bridge.bus_number(), 12)


class WorkerTest(unittest.TestCase):
    def setUp(self):
        self.bus = ProbeBus()
        self.worker = Jetson_I2C_Handler(transport_factory=lambda: self.bus, bus_gap=.001,
                                         command_limit=4, command_burst=2)
        self.worker.register_device("pitch", 0x55)
        self.worker.register_device("dummy", 0x33)
        self.addCleanup(self.worker.close)

    def test_one_transaction_completes_once_and_validation_completes_with_error(self):
        transaction = I2CTransaction(0x55, 12, readCount=1)
        self.worker.submitTransaction(transaction)
        with self.assertRaises(ValueError):
            self.worker.submitTransaction(transaction)
        self.worker.startDriverThread()
        self.assertEqual(I2CResult(transaction, bytes).result(.5), b"\x01")
        self.assertEqual([(address, payload) for address, payload, _ in self.bus.calls], [(0x55, b"\x0c")])
        invalid = I2CTransaction(0x30, 1, readCount=1)
        self.worker.submitTransaction(invalid)
        with self.assertRaises(ValueError):
            I2CResult(invalid).result(.5)

    def test_replaceable_commands_are_bounded_and_unrelated_commands_are_preserved(self):
        sent = []
        older = self.worker.submit(lambda _: sent.append("old"), replace_key=("pitch", "angle"))
        newer = self.worker.submit(lambda _: sent.append("new"), replace_key=("pitch", "angle"))
        first = self.worker.submit(lambda _: sent.append("first relative"))
        second = self.worker.submit(lambda _: sent.append("second relative"))
        fourth = self.worker.submit(lambda _: sent.append("last"))
        with self.assertRaisesRegex(RuntimeError, "queue is full"):
            self.worker.submit(lambda _: None)
        self.worker.startDriverThread()
        with self.assertRaises(CancelledError):
            older.result(.5)
        for request in (newer, first, second, fourth):
            request.result(.5)
        self.assertEqual(sent, ["new", "first relative", "second relative", "last"])

    def test_failed_duplicate_safe_poll_does_not_starve_dummy_concurrent_with_commands(self):
        entered, proceed, dummy_called = Event(), Event(), Event()
        order = []

        def failed(transfer):
            entered.set()
            proceed.wait(.5)
            transfer(I2CTransaction(0x55, 4, readCount=1))
            raise TimeoutError("injected")

        def dummy(transfer):
            transfer(I2CTransaction(0x33, 9, readCount=1))
            order.append("dummy")
            dummy_called.set()

        self.worker.register_poll("pitch", "angle", .015, failed)
        self.worker.register_poll("dummy", "input", .015, dummy)
        with self.assertRaises(ValueError):
            self.worker.register_poll("pitch", "angle", .002, failed)
        self.worker.startDriverThread()
        self.assertTrue(entered.wait(.5))
        for index in range(4):
            def command(transfer, number=index):
                transfer(I2CTransaction(0x55, 7, bytes([number])))
                order.append(number)
            self.worker.submit(command)
        self.assertEqual(self.bus.calls, [])
        proceed.set()
        self.assertTrue(dummy_called.wait(.5))
        self.assertLessEqual(order.index("dummy"), 2)
        self.worker.stopDriverThread()
        self.assertFalse(self.bus.overlap)
        self.assertTrue(self.bus.closed)
        self.assertEqual(sum(address == 0x55 and payload == b"\x04" for address, payload, _ in self.bus.calls), 1)

    def test_firmware_enum_is_always_immutable(self):
        with TemporaryDirectory() as directory:
            header = Path(directory) / "config.h"
            header.write_text("enum class I2C_ADDRESS_MAP { READY = 0x01, CURRENT_ANGLE, TARGET_ANGLE = 9 };")
            value = address_map_grabber(header)
            self.assertIsInstance(value, frozendict)
            self.assertEqual(dict(value), {"READY": 1, "CURRENT_ANGLE": 2, "TARGET_ANGLE": 9})
