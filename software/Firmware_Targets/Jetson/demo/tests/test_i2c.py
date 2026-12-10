from concurrent.futures import CancelledError
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event, Lock
from time import monotonic, sleep
import unittest

from frozendict import frozendict

from Jetson.I2C_Driver.I2C_Devices.address_map_grabber import address_map_grabber
from Jetson.I2C_Driver.I2C_Handler import I2CResult, I2CTransaction, Jetson_I2C_Handler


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
