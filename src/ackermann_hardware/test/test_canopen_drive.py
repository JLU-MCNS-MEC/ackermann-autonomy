import pytest

from ackermann_hardware.canopen_drive import CanopenDrive
from ackermann_hardware.socket_can import CanFrame


class Bus:
    last_error = 'simulated bus failure'

    def __init__(self):
        self.registers = {}
        self.reply = None
        self.fail_target = False

    def send(self, ident, data):
        if ident == 0:
            return True
        node = ident - 0x600
        index = int.from_bytes(data[1:3], 'little')
        if data[0] == 0x40:
            value = self.registers.get((node, index), 0)
            payload = b'\x43' + data[1:4] + value.to_bytes(4, 'little', signed=True)
        else:
            if self.fail_target and index == 0x60ff and node == 2 and any(data[4:]):
                return False
            value = int.from_bytes(data[4:], 'little', signed=True)
            self.registers[node,index] = value
            if index == 0x6060:
                self.registers[node,0x6061] = value
            if index == 0x6040:
                self.registers[node,0x6041] = {6:0x21,7:0x23,15:0x27}[value]
            payload = b'\x60' + data[1:4] + bytes(4)
        self.reply = CanFrame(0x580 + node, payload)
        return True

    def receive(self, timeout):
        reply, self.reply = self.reply, None
        return reply


def test_velocity_mode_and_feedback():
    bus = Bus()
    drive = CanopenDrive(bus)
    assert drive.enable(True) and drive.set_rpm(60,-60)
    assert bus.registers[2,0x60ff] == -600
    bus.registers[2,0x6069] = -593
    assert drive.request_speed() and drive.feedback.rpm_axis2 == -59.3
    assert drive.request_load() and drive.enable(False)


def test_partial_write_stops_both_axes():
    bus = Bus()
    drive = CanopenDrive(bus)
    bus.fail_target = True
    assert not drive.set_rpm(10,-10)
    for node in drive.nodes:
        assert bus.registers[node,0x60ff] == 0
        assert bus.registers[node,0x6040] == 7
    with pytest.raises(ValueError):
        CanopenDrive(bus,1,1)
