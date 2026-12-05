import time
import unittest
import io
import json
import socket
import struct
import tempfile
from pathlib import Path
from unittest.mock import patch, MagicMock
import server
from server import Bus, Controller, speed_value

class SteeringTests(unittest.TestCase):
    def test_apply_read_and_disable(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            chip = root/'pwmchip0'
            ch = chip/'pwm0'
            ch.mkdir(parents=True)
            (chip/'device').symlink_to(root/'fe20c000.pwm')
            (ch/'enable').write_text('0')
            (ch/'polarity').write_text('normal')
            steering = server.Steering()
            with patch('server.Path', return_value=root):
                self.assertEqual(steering.apply(1500), {'pulse':1500})
                self.assertEqual(steering.read_pulse(),1500)
                with self.assertRaises(ValueError):
                    steering.apply(2000)
                steering.apply(None)
                self.assertIsNone(steering.read_pulse())
                self.assertEqual((ch/'enable').read_text(),'0')

class BusTests(unittest.TestCase):
    def make_bus(self, replies):
        fake = MagicMock()
        fake.recvmsg.side_effect = [(struct.pack('=IB3x8s', cid, 8, data), [], flags, None) for cid, data, flags in replies]
        with patch('server.socket.socket', return_value=fake):
            bus = Bus()
        return bus, fake

    def test_signed_read_skips_echo_and_unrelated(self):
        data = bytes.fromhex('43ff60009cffffff')
        bus, _ = self.make_bus([(0x581, data, socket.MSG_DONTROUTE), (0x582, data, 0), (0x581, data, 0)])
        with patch('server.select.select', return_value=([1], [], [])):
            self.assertEqual(bus.request(1, 0x60ff, signed=True), -100)

    def test_negative_write_and_activate(self):
        bus, fake = self.make_bus([(0x581, bytes.fromhex('60ff600000000000'), 0)])
        with patch('server.select.select', return_value=([1], [], [])):
            self.assertEqual(bus.request(1, 0x60ff, -100, 4), -100)
        sent = fake.send.call_args[0][0]
        self.assertEqual(sent[-4:], bytes.fromhex('9cffffff'))
        bus.activate(2)
        self.assertEqual(fake.send.call_args[0][0][8:10], b'\x01\x02')

    def test_abort_malformed_read_and_write(self):
        for command, value in [(0x80, None), (0x20, None), (0x43, 0)]:
            data = bytes([command, 0x40, 0x60, 0, 0, 0, 0, 0])
            bus, _ = self.make_bus([(0x581, data, 0)])
            with patch('server.select.select', return_value=([1], [], [])):
                with self.assertRaises(RuntimeError):
                    bus.request(1, 0x6040, value)

    def test_timeout(self):
        bus, _ = self.make_bus([])
        with patch('server.time.monotonic', side_effect=[0, 0, 1]), patch('server.select.select', return_value=([], [], [])):
            with self.assertRaises(TimeoutError):
                bus.request(1, 0x6041)

class FakeBus:
    def __init__(self):
        self.log = []
        self.writes = []
        self.data = {}
        self.fail = None
        for node in (1, 2):
            self.data.update({(node, 0x6041): 0x33, (node, 0x6061): 3,
                              (node, 0x603f): 0, (node, 0x60ff): 0})
        for index, value in [(0x4506, 201), (0x4507, 1000), (0x450b, 1000),
                             (0x450c, 2), (0x2102, 20), (0x3102, 20)]:
            self.data[1, index] = value

    def request(self, node, index, value=None, size=2, signed=False):
        if self.fail == (node, index):
            raise TimeoutError('injected timeout')
        if value is not None:
            self.writes.append((node, index, value))
            self.data[node, index] = value
            if index == 0x6040:
                self.data[node, 0x6041] = {6: 0x31, 7: 0x33, 15: 0x37}[value]
            return value
        return self.data.get((node, index), 0)

    def activate(self, node):
        pass

class ControlTests(unittest.TestCase):
    def setUp(self):
        self.bus = FakeBus()
        self.control = Controller(self.bus)

    def test_speed_limits_and_signed_values(self):
        self.assertEqual(speed_value(-140), -1400)
        self.assertEqual(speed_value(140), 1400)
        self.assertEqual(speed_value(12.5), 125)
        for value in [141, -141, float('nan'), float('inf'), 'bad']:
            with self.assertRaises(ValueError):
                speed_value(value)

    def test_connect_reads_configuration_and_disables(self):
        self.control.connect()
        self.assertTrue(self.control.snapshot()['connected'])
        self.assertFalse(self.control.active)
        self.assertEqual(self.control.parameters['站号'], 201)

    def test_bad_watchdog_blocks_connection(self):
        self.bus.data[1, 0x450b] = 0
        with self.assertRaises(RuntimeError):
            self.control.connect()
        self.assertFalse(self.control.connected)

    def test_wrong_mode_blocks_connection(self):
        self.bus.data[2, 0x6061] = 1
        with self.assertRaises(RuntimeError):
            self.control.connect()

    def test_disconnected_start_is_rejected(self):
        with self.assertRaises(RuntimeError):
            self.control.start({'1': 10, '2': 0})

    def test_single_axis_start_does_not_enable_other_axis(self):
        self.control.connect()
        with patch('server.time.sleep'):
            self.control.start({'1': -10, '2': 0})
        self.assertEqual(self.bus.data[1, 0x60ff], -100)
        self.assertEqual(self.bus.data[2, 0x6041], 0x33)
        self.assertTrue(self.control.active)

    def test_invalid_speed_never_enables(self):
        self.control.connect()
        with self.assertRaises(ValueError):
            self.control.start({'1': 141, '2': 0})
        self.assertFalse(any(i == 0x6040 and v == 15 for _, i, v in self.bus.writes))

    def test_browser_watchdog_stops_both_axes(self):
        self.control.connect()
        with patch('server.time.sleep'):
            self.control.start({'1': 10, '2': -10})
        self.control.deadline = time.monotonic()-1
        self.control.tick()
        for node in (1, 2):
            self.assertEqual(self.bus.data[node, 0x60ff], 0)
            self.assertFalse(self.bus.data[node, 0x6041] & 4)
        self.assertFalse(self.control.active)

    def test_failed_poll_stops_and_disconnects(self):
        self.control.connect()
        self.control.active = True
        self.control.deadline = time.monotonic()+2
        self.bus.fail = (1, 0x5000)
        self.control.tick()
        self.assertFalse(self.control.connected)
        self.assertFalse(self.control.active)
        self.assertEqual(self.bus.data[2, 0x6041], 0x33)

    def test_disable_attempts_other_axis_after_timeout(self):
        self.bus.fail = (1, 0x60ff)
        self.assertFalse(self.control.stop())
        self.assertIn((2, 0x6040, 7), self.bus.writes)
        self.assertIn('停止未完全确认', self.control.error)

    def test_fault_on_start_runs_cleanup(self):
        self.control.connect()
        self.bus.data[2, 0x603f] = 7
        with self.assertRaises(RuntimeError):
            self.control.start({'1': 10, '2': 10})
        self.assertEqual(self.bus.data[1, 0x60ff], 0)

    def test_overspeed_stops(self):
        self.control.connect()
        self.control.active = True
        self.control.deadline = time.monotonic()+2
        self.bus.data[1, 0x5000] = 161
        self.control.tick()
        self.assertFalse(self.control.active)

class HttpTests(unittest.TestCase):
    def test_http_controls_auth_validation_and_shutdown(self):
        bus = FakeBus()
        http = MagicMock()
        def factory(address, handler):
            self.assertEqual(address, ('127.0.0.1', 8765))
            def request(method, path, data=None, token=server.TOKEN):
                obj = object.__new__(handler)
                body = json.dumps(data or {}).encode()
                obj.path = path
                obj.headers = {'X-Control-Token': token, 'Content-Length': str(len(body))}
                obj.rfile = io.BytesIO(body)
                obj.wfile = io.BytesIO()
                obj.send_response = MagicMock()
                obj.send_header = MagicMock()
                obj.end_headers = MagicMock()
                getattr(obj, 'do_'+method)()
                return obj.send_response.call_args[0][0], obj.wfile.getvalue()
            def exercise():
                self.assertEqual(request('GET', '/')[0], 200)
                self.assertEqual(request('GET', '/bad')[0], 404)
                self.assertEqual(request('POST', '/api/connect', token='bad')[0], 403)
                self.assertEqual(request('POST', '/api/connect')[0], 200)
                self.assertEqual(request('POST', '/api/nope')[0], 400)
                self.assertEqual(request('POST', '/api/start', {'values': {'1': 141, '2': 0}})[0], 400)
                with patch('server.time.sleep'):
                    self.assertEqual(request('POST', '/api/start', {'values': {'1': 10, '2': 0}})[0], 200)
                self.assertEqual(request('POST', '/api/heartbeat')[0], 200)
                self.assertTrue(json.loads(request('GET', '/api/state')[1])['active'])
                self.assertEqual(request('POST', '/api/stop')[0], 200)
            http.serve_forever.side_effect = exercise
            return http
        with patch('server.Bus', return_value=bus), patch('server.signal.signal'), patch('server.threading.Thread'), patch('server.fcntl.flock'), patch('server.ThreadingHTTPServer', side_effect=factory):
            server.serve()
        self.assertEqual(bus.data[1, 0x60ff], 0)
        http.server_close.assert_called_once()

if __name__ == '__main__':
    unittest.main()
