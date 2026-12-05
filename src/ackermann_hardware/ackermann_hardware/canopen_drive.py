"""DS20270C CANopen profile velocity backend (speed units: 0.1 rpm)."""
import struct
import time

from .ds20270c_vendor import DriveFeedback


class CanopenDrive:
    def __init__(self, bus, left=1, right=2):
        if left == right or not all(1 <= node <= 127 for node in (left, right)):
            raise ValueError('expected two distinct CANopen node IDs')
        self.bus = bus
        self.nodes = (left, right)
        self.feedback = DriveFeedback()

    def _sdo(self, node, index, value=None, size=0):
        key = struct.pack('<HB', index, 0)
        cmd = 0x40 if value is None else {1: 0x2f, 2: 0x2b, 4: 0x23}[size]
        payload = b'' if value is None else value.to_bytes(size, 'little', signed=True)
        if not self.bus.send(0x600 + node, (bytes([cmd]) + key + payload).ljust(8, b'\0')):
            raise OSError(self.bus.last_error)
        end = time.monotonic() + 0.05
        while time.monotonic() < end:
            frame = self.bus.receive(max(0, end - time.monotonic()))
            if frame is None:
                break
            data = frame.data
            if frame.can_id != 0x580 + node or len(data) != 8 or data[1:4] != key:
                continue
            if value is not None and data[0] == 0x60:
                return
            if value is None and data[0] in (0x43, 0x47, 0x4b, 0x4f):
                return int.from_bytes(data[4:8-((data[0] >> 2) & 3)], 'little',
                                      signed=index in (0x6069, 0x6077))
            raise OSError(f'node {node} SDO {index:04x}: {data.hex()}')
        raise TimeoutError(f'node {node} SDO {index:04x}')

    def _disable(self):
        ok = True
        for index, value, size in ((0x60ff, 0, 4), (0x6040, 7, 2)):
            for node in self.nodes:
                try:
                    self._sdo(node, index, value, size)
                except OSError:
                    ok = False
        return ok

    def enable(self, enabled):
        if not enabled:
            return self._disable()
        try:
            for node in self.nodes:
                if self._sdo(node, 0x603f) or self._sdo(node, 0x6041) & 8:
                    raise OSError('drive fault')
                if not self.bus.send(0, bytes((1, node))):
                    raise OSError('NMT start failed')
                self._sdo(node, 0x60ff, 0, 4)
                self._sdo(node, 0x6060, 3, 1)
                for word, state in ((6, 0x21), (7, 0x23), (15, 0x27)):
                    self._sdo(node, 0x6040, word, 2)
                    end = time.monotonic() + 0.4
                    while self._sdo(node, 0x6041) & 0x6f != state:
                        if time.monotonic() >= end:
                            raise OSError('drive state transition timed out')
                        time.sleep(.01)
                if self._sdo(node, 0x6061) != 3:
                    raise OSError('profile velocity mode inactive')
        except OSError:
            self._disable()
            return False
        return True

    def set_rpm(self, left, right):
        try:
            for node, rpm in zip(self.nodes, (left, right)):
                self._sdo(node, 0x60ff, round(rpm * 10), 4)
        except OSError:
            self._disable()
            return False
        return True

    def request_speed(self):
        try:
            values = [self._sdo(n, 0x6069) / 10 for n in self.nodes]
        except OSError:
            return False
        self.feedback.rpm_axis1, self.feedback.rpm_axis2 = values
        return True

    def request_load(self):
        try:
            values = [self._sdo(n, 0x6077) for n in self.nodes]
        except OSError:
            return False
        self.feedback.load_permille_axis1, self.feedback.load_permille_axis2 = values
        return True
