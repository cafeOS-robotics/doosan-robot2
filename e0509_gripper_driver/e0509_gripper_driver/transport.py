"""Byte transports for Modbus RTU frames.

FlangeTransport goes through dsr_controller2's flange services
(<prefix>/serial_transact, serial_open), which drain stale bytes, write, wait
pre_read_delay_ms and read until the expected size arrives.
"""
import threading
import time


class TransportError(Exception):
    pass


class Transport:
    def transact(self, tx, expected):
        """Send one frame, return the reply bytes. Raise TransportError on no reply."""
        raise NotImplementedError

    def open(self):
        """Prepare the port. Return (ok, message)."""
        return True, 'no-op'

    def ready(self):
        """True when the transport can be used (services up)."""
        return True


def _wait(future, timeout):
    done = threading.Event()
    future.add_done_callback(lambda _f: done.set())
    if not done.wait(timeout):
        future.cancel()
        return None
    return future.result()


class FlangeTransport(Transport):
    def __init__(self, node, prefix='/dsr01/flange', port=1, baudrate=57600,
                 timeout_s=1.0, pre_read_delay_ms=150, callback_group=None):
        from dsr_msgs2.srv import FlangeSerialClose, FlangeSerialOpen, FlangeSerialTransact
        self._close_type = FlangeSerialClose
        self._open_type = FlangeSerialOpen
        self._transact_type = FlangeSerialTransact
        self.port = port
        self.baudrate = baudrate
        self.timeout_s = timeout_s
        self.pre_read_delay_ms = pre_read_delay_ms
        self._transact = node.create_client(FlangeSerialTransact, f'{prefix}/serial_transact',
                                            callback_group=callback_group)
        self._open = node.create_client(FlangeSerialOpen, f'{prefix}/serial_open',
                                        callback_group=callback_group)
        self._close = node.create_client(FlangeSerialClose, f'{prefix}/serial_close',
                                         callback_group=callback_group)

    def ready(self):
        return self._transact.service_is_ready()

    def open(self):
        """Close, then open the port. After a controller restart, an open on a port the
        controller still considered open returned 'opened' but the gripper never answered;
        close + open fixed it (2026-12-26)."""
        if not self._open.service_is_ready():
            return False, 'serial_open service not available'
        if self._close.service_is_ready():
            _wait(self._close.call_async(self._close_type.Request(port=self.port)), 5.0)
            time.sleep(0.2)
        req = self._open_type.Request(port=self.port, baudrate=self.baudrate)
        res = _wait(self._open.call_async(req), 5.0)
        if res is None:
            return False, 'serial_open timed out'
        time.sleep(0.2)   # manual: wait >= 100 ms after open
        return res.success, res.message

    def transact(self, tx, expected):
        if not self._transact.service_is_ready():
            raise TransportError('serial_transact service not available')
        req = self._transact_type.Request(
            port=self.port, tx=list(bytes(tx)), expected_size=expected,
            timeout_s=float(self.timeout_s), pre_read_delay_ms=self.pre_read_delay_ms)
        res = _wait(self._transact.call_async(req), self.timeout_s + 3.0)
        if res is None:
            raise TransportError('serial_transact call timed out')
        if not res.success or not res.rx:
            raise TransportError(f'no reply: {res.message}')
        return bytes(res.rx)
