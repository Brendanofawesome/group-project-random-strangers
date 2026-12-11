"""Single-owner I2C transport and scheduler. Importing this module needs no hardware."""
from __future__ import annotations

from collections import deque
from concurrent.futures import Future
from dataclasses import dataclass, field
import errno
from math import isfinite
from threading import Condition, Event, Lock, Thread
from time import monotonic
from typing import Callable, Generic, Protocol, TypeVar

import logging

from .cp2112 import CP2112

log = logging.getLogger(__name__)
T = TypeVar("T")


class Transport(Protocol):
    def transfer(self, address: int, payload: bytes, read_count: int) -> bytes: ...
    def close(self) -> None: ...


class SMBusTransport:
    def __init__(self, bus_number: int):
        from smbus2 import SMBus, i2c_msg

        self.bus = SMBus(bus_number)
        self.message = i2c_msg

    def transfer(self, address: int, payload: bytes, read_count: int) -> bytes:
        messages = [self.message.write(address, payload)] if payload else []
        read = self.message.read(address, read_count) if read_count else None
        if read is not None:
            messages.append(read)
        self.bus.i2c_rdwr(*messages)
        return bytes(read) if read is not None else b""

    def close(self) -> None:
        self.bus.close()


@dataclass(slots=True)
class I2CTransaction:
    deviceAddress: int
    registerAddress: int | None = None
    writeData: bytes = b""
    readCount: int = 0
    readData: bytes | None = field(default=None, init=False)
    error: Exception | None = field(default=None, init=False)
    done: Event = field(default_factory=Event, init=False)
    _pending: bool = field(default=False, init=False, repr=False)
    _lock: Lock = field(default_factory=Lock, init=False, repr=False)


class I2CResult(Generic[T]):
    def __init__(self, transaction: I2CTransaction, decoder: Callable[[bytes], T] | None = None):
        self.transaction = transaction
        self.decoder = decoder

    def done(self) -> bool:
        return self.transaction.done.is_set()

    def wait(self, timeout: float | None = None) -> bool:
        return self.transaction.done.wait(timeout)

    def result(self, timeout: float | None = None) -> T | None:
        if not self.wait(timeout):
            raise TimeoutError("I2C request is still outstanding")
        if self.transaction.error is not None:
            raise self.transaction.error
        if self.decoder is not None:
            return self.decoder(self.transaction.readData or b"")
        return None


Transfer = Callable[[I2CTransaction], bytes]
Operation = Callable[[Transfer], T]


@dataclass(slots=True)
class Poll:
    key: tuple[str, str]
    callback: Operation[None]
    interval: float
    next_due: float = 0.0
    last_started: float | None = None
    in_progress: bool = False
    failures: int = 0
    error: str | None = None
    last_warning: float = float("-inf")
    reported_error: bool = False


@dataclass(slots=True)
class Command(Generic[T]):
    callback: Operation[T]
    future: Future[T]
    replace_key: tuple[str, str] | None


class Jetson_I2C_Handler:
    """Own a bus on one thread. Polls and command callbacks receive its transfer method."""

    def __init__(self, i2c_bus_id: int = 1, *,
                 transport_factory: Callable[[], Transport] | None = None,
                 bus_gap: float = 0.004, command_limit: int = 12,
                 command_burst: int = 3, max_backoff: float = 2.0,
                 i2c_transmitter_timeout: float = 10.0,
                 reset_transmitter: Callable[[], bool] | None = None):
        if bus_gap < 0 or command_limit < 1 or command_burst < 1 or max_backoff <= 0:
            raise ValueError("Invalid I2C scheduler settings")
        if not isfinite(i2c_transmitter_timeout) or i2c_transmitter_timeout < 0:
            raise ValueError("Invalid I2C transmitter timeout")
        if transport_factory is None:
            bridge = CP2112(i2c_bus_id) if i2c_transmitter_timeout else None
            transport_factory = lambda: SMBusTransport(bridge.bus_number() if bridge else i2c_bus_id)
            if reset_transmitter is None and bridge is not None:
                reset_transmitter = bridge.reset
        self._factory = transport_factory
        self._reset_transmitter = reset_transmitter if i2c_transmitter_timeout else None
        self._transmitter_timeout = i2c_transmitter_timeout
        self._reset_due: float | None = None
        self._transport: Transport | None = None
        self._bus_gap = bus_gap
        self._command_limit = command_limit
        self._command_burst = command_burst
        self._max_backoff = max_backoff
        self._devices: dict[int, tuple[str, float]] = {}
        self._polls: dict[tuple[str, str], Poll] = {}
        self._commands: deque[Command] = deque()
        self._condition = Condition()
        self._stop = Event()
        self._thread = Thread(target=self._run, name="i2c", daemon=True)
        self._last_bus_finish = 0.0
        self._last_device_finish: dict[int, float] = {}
        self._active_since: float | None = None
        self._open_after = 0.0
        self._open_error: str | None = None

    def register_device(self, device_name: str, i2cAddress: int,
                        errors_supported: bool = False, *, min_gap: float = 0.0) -> bool:
        """Register an address. Device-specific error polls use register_poll."""
        if errors_supported:
            raise ValueError("Register the device's error poll with register_poll")
        with self._condition:
            if not 0x08 <= i2cAddress <= 0x77 or i2cAddress in self._devices or min_gap < 0:
                return False
            self._devices[i2cAddress] = (device_name, min_gap)
            return True

    def register_poll(self, device: str, operation: str, interval: float,
                      callback: Operation[None]) -> None:
        if interval <= 0:
            raise ValueError("Polling interval must be positive")
        key = (device, operation)
        with self._condition:
            if key in self._polls:
                raise ValueError(f"Duplicate poll: {key}")
            self._polls[key] = Poll(key, callback, interval)
            self._condition.notify()

    def submit(self, callback: Operation[T], *,
               replace_key: tuple[str, str] | None = None) -> Future[T]:
        """Enqueue a command. Use replace_key only for replaceable absolute intents."""
        future: Future[T] = Future()
        command = Command(callback, future, replace_key)
        removed: Command | None = None
        with self._condition:
            if self._stop.is_set():
                raise RuntimeError("I2C worker is stopping")
            if replace_key is not None:
                for index, queued in enumerate(self._commands):
                    if queued.replace_key == replace_key:
                        removed = queued
                        self._commands[index] = command
                        break
            if removed is None:
                if len(self._commands) >= self._command_limit:
                    raise RuntimeError("I2C command queue is full")
                self._commands.append(command)
            self._condition.notify()
        if removed is not None:
            removed.future.cancel()
        return future

    def cancel_pending(self, keys: set[tuple[str, str]]) -> None:
        if not keys:
            return
        with self._condition:
            removed = [item for item in self._commands if item.replace_key in keys]
            self._commands = deque(item for item in self._commands if item.replace_key not in keys)
        for item in removed:
            item.future.cancel()

    def submitTransaction(self, transaction: I2CTransaction) -> None:
        """Compatibility entry point for a one-off raw transaction."""
        def complete(future: Future[bytes]) -> None:
            try:
                transaction.readData = future.result()
            except Exception as error:
                transaction.error = error
            finally:
                transaction.done.set()

        with transaction._lock:
            if transaction._pending or transaction.done.is_set():
                raise ValueError("Submit a fresh I2CTransaction")
            future = self.submit(lambda transfer: transfer(transaction))
            transaction._pending = True
        future.add_done_callback(complete)

    def startDriverThread(self) -> None:
        self._thread.start()

    def stopDriverThread(self, timeout: float = 2.0) -> None:
        self._stop.set()
        with self._condition:
            pending = list(self._commands)
            self._commands.clear()
            self._condition.notify_all()
        for item in pending:
            item.future.cancel()
        if self._thread.ident is not None:
            self._thread.join(timeout)
            if self._thread.is_alive():
                raise TimeoutError("I2C worker still owns a blocked transfer")

    close = stopDriverThread

    def health(self, blocked_after: float) -> str | None:
        with self._condition:
            if self._active_since is not None and monotonic() - self._active_since > blocked_after:
                return "I2C transfer stalled"
            return self._open_error

    def _run(self) -> None:
        consecutive_commands = 0
        try:
            while not self._stop.is_set():
                with self._condition:
                    if self._stop.is_set():
                        break
                    now = monotonic()
                    reset_due = self._reset_due is not None and self._reset_due <= now
                    earliest = min(self._polls.values(), key=lambda item: item.next_due, default=None)
                    due = earliest is not None and earliest.next_due <= now
                    if reset_due:
                        job = poll = None
                    elif self._commands and (not due or consecutive_commands < self._command_burst):
                        job = self._commands.popleft()
                        poll = None
                    elif due:
                        job = None
                        poll = earliest
                        poll.in_progress = True
                        poll.last_started = now
                    else:
                        deadlines = [deadline for deadline in (
                            earliest.next_due if earliest is not None else None, self._reset_due,
                        ) if deadline is not None]
                        self._condition.wait(min(deadlines) - now if deadlines else None)
                        continue
                if reset_due:
                    self._recover_transmitter()
                elif job is not None:
                    if job.future.set_running_or_notify_cancel():
                        try:
                            job.future.set_result(job.callback(self._transfer))
                        except Exception as error:
                            job.future.set_exception(error)
                    consecutive_commands += 1
                elif poll is not None:
                    self._poll(poll)
                    consecutive_commands = 0
        finally:
            if self._transport is not None:
                self._transport.close()

    def _recover_transmitter(self) -> None:
        # Only a new failed transfer can start another reset window.
        self._reset_due = None
        if self._stop.is_set() or self._reset_transmitter is None:
            return
        try:
            if not self._reset_transmitter():
                return
            transport, self._transport = self._transport, None
            self._open_after = monotonic() + self._max_backoff
            with self._condition:
                self._open_error = "CP2112 reset sent. Waiting for USB re-enumeration."
            log.warning("%s", self._open_error)
            if transport is not None:
                transport.close()
        except OSError as error:
            log.warning("CP2112 reset could not complete: %s", error)

    def _poll(self, poll: Poll) -> None:
        try:
            poll.callback(self._transfer)
        except Exception as error:
            message = str(error)
            now = monotonic()
            if not poll.reported_error and now - poll.last_warning >= 3:
                log.warning("I2C %s/%s: %s", *poll.key, message)
                poll.last_warning = now
                poll.reported_error = True
            poll.error = message
            poll.failures += 1
        else:
            if poll.reported_error:
                log.info("I2C %s/%s recovered", *poll.key)
                poll.reported_error = False
            poll.failures = 0
            poll.error = None
        finally:
            delay = min(self._max_backoff, poll.interval * 2 ** min(poll.failures, 10))
            poll.next_due = monotonic() + max(poll.interval, delay)
            poll.in_progress = False

    def _transfer(self, transaction: I2CTransaction) -> bytes:
        address = transaction.deviceAddress
        register = transaction.registerAddress
        if type(address) is not int or address not in self._devices:
            raise ValueError("Unregistered I2C address")
        if register is not None and (type(register) is not int or not 0 <= register <= 255):
            raise ValueError("I2C register must be one byte")
        if type(transaction.readCount) is not int or not 0 <= transaction.readCount <= 8192:
            raise ValueError("Invalid I2C read length")
        if not isinstance(transaction.writeData, bytes):
            raise ValueError("I2C payload must be bytes")
        payload = transaction.writeData
        if register is not None:
            payload = bytes([register]) + payload
        if not payload and not transaction.readCount:
            raise ValueError("Empty I2C transfer")

        now = monotonic()
        earliest = max(self._last_bus_finish + self._bus_gap,
                       self._last_device_finish.get(address, 0.0) + self._devices[address][1])
        if self._stop.wait(max(0.0, earliest - now)):
            raise RuntimeError("I2C worker is stopping")
        with self._condition:
            self._active_since = monotonic()
            started = self._active_since
        try:
            if self._transport is None:
                self._open_transport()
            try:
                response = self._transport.transfer(address, payload, transaction.readCount)
            except OSError as error:
                if error.errno in (errno.EBADF, errno.ENODEV, errno.ESHUTDOWN):
                    self._transport.close()
                    self._transport = None
                    self._open_after = monotonic() + self._max_backoff
                    with self._condition:
                        self._open_error = "I2C adapter disappeared. Waiting to reopen."
                raise
            if len(response) != transaction.readCount:
                raise OSError(f"Expected {transaction.readCount} I2C bytes, received {len(response)}")
            self._reset_due = None
            return response
        except OSError:
            if self._reset_transmitter is not None and self._reset_due is None:
                self._reset_due = started + self._transmitter_timeout
            raise
        finally:
            finished = monotonic()
            self._last_bus_finish = finished
            self._last_device_finish[address] = finished
            with self._condition:
                self._active_since = None

    def _open_transport(self) -> None:
        if monotonic() < self._open_after:
            raise OSError(self._open_error or "I2C bus unavailable")
        try:
            self._transport = self._factory()
        except (OSError, ImportError) as error:
            self._open_after = monotonic() + self._max_backoff
            with self._condition:
                self._open_error = f"I2C bus unavailable: {error}"
            raise OSError(self._open_error) from error
        with self._condition:
            self._open_error = None
