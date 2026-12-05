"""Local SocketCAN panel. No third-party runtime dependencies."""
import collections
import fcntl
import json
import math
from pathlib import Path
import secrets
import select
import signal
import socket
import struct
import threading
import time
import os
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

ROOT = Path(__file__).parent
TOKEN = secrets.token_urlsafe(24)

class Steering:
    def __init__(self):
        self.lock = threading.Lock()
        self.channel = None
        self.value = None

    def apply(self, pulse):
        if pulse is not None and (type(pulse) is not int or not 1395 <= pulse <= 1605):
            raise ValueError('转向指令范围为 1395–1605 µs')
        with self.lock:
            if self.channel is None and pulse is not None:
                chip = next((p for p in Path('/sys/class/pwm').glob('pwmchip*')
                             if (p/'device').resolve().name == 'fe20c000.pwm'), None)
                if chip is None:
                    raise RuntimeError('GPIO12 PWM 控制器未就绪')
                ch = chip/'pwm0'
                if not ch.exists():
                    (chip/'export').write_text('0')
                    for _ in range(50):
                        if os.access(ch/'period', os.W_OK):
                            break
                        time.sleep(.02)
                if (ch/'enable').read_text().strip() != '0':
                    raise RuntimeError('PWM 已由其他程序启用')
                if (ch/'polarity').read_text().strip() != 'normal':
                    raise RuntimeError('PWM 极性异常')
                (ch/'period').write_text('20000000')
                self.channel = ch
            if self.channel is not None:
                if pulse is None:
                    (self.channel/'enable').write_text('0')
                    self.channel = None
                else:
                    (self.channel/'duty_cycle').write_text(str(pulse * 1000))
                    (self.channel/'enable').write_text('1')
            self.value = pulse
            return {'pulse':pulse}

    def read_pulse(self):
        with self.lock:
            if self.channel is None or (self.channel/'enable').read_text().strip() == '0':
                return None
            return int((self.channel/'duty_cycle').read_text()) // 1000

def speed_value(value):
    value = float(value)
    if not math.isfinite(value) or abs(value) > 140:
        raise ValueError('速度必须在 -140～140 rpm 以内')
    return round(value * 10)

class Bus:
    def __init__(self):
        self.sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self.sock.bind(('can0',))
        self.sock.settimeout(.25)
        self.log = collections.deque(maxlen=120)

    def request(self, node, index, value=None, size=2, signed=False):
        command = 0x40 if value is None else {2: 0x2b, 4: 0x23}[size]
        payload = bytes([command, index & 255, index >> 8, 0])
        payload += bytes(4) if value is None else int(value).to_bytes(4, 'little', signed=True)
        self.sock.send(struct.pack('=IB3x8s', 0x600 + node, 8, payload))
        end = time.monotonic() + .25
        while time.monotonic() < end:
            if not select.select([self.sock], [], [], .02)[0]:
                continue
            raw, _, flags, _ = self.sock.recvmsg(16)
            cid, length, data = struct.unpack('=IB3x8s', raw)
            if flags & socket.MSG_DONTROUTE or cid != 0x580 + node or length != 8 or data[1:4] != payload[1:4]:
                continue
            self.log.append({'time': time.strftime('%H:%M:%S'), 'tx': f'{0x600+node:03X} {payload.hex(" ")}', 'rx': f'{cid:03X} {data.hex(" ")}'})
            if data[0] == 0x80:
                raise RuntimeError(f'SDO 拒绝：{data[4:].hex()}')
            if value is not None:
                if data[0] != 0x60:
                    raise RuntimeError('写入未确认')
                return value
            if data[0] not in (0x43, 0x47, 0x4b, 0x4f):
                raise RuntimeError('无法解析回复')
            count = 4 - ((data[0] >> 2) & 3)
            return int.from_bytes(data[4:4+count], 'little', signed=signed)
        raise TimeoutError(f'节点 {node} 对象 0x{index:04X} 无回复')

    def activate(self, node):
        self.sock.send(struct.pack('=IB3x8s', 0, 2, bytes([1, node])))

class Controller:
    def __init__(self, bus):
        self.bus = bus
        self.lock = threading.RLock()
        self.active = False
        self.connected = False
        self.deadline = 0
        self.error = '尚未连接。请确认 PCAN 已设置为 1 Mbit/s。'
        self.axes = {}
        self.parameters = {}
        self.updated = 0
        self.running = True

    def stop(self):
        self.active = False
        errors = []
        # Attempt both nodes even when one node does not acknowledge.
        for node in (1, 2):
            for index, value, size in ((0x60ff, 0, 4), (0x6040, 7, 2)):
                try:
                    self.bus.request(node, index, value, size)
                except Exception as exc:
                    errors.append(str(exc))
        for node in (1, 2):
            try:
                state = self.bus.request(node, 0x6041)
                target = self.bus.request(node, 0x60ff, signed=True)
                if state & 4 or target:
                    errors.append(f'节点 {node} 停止未确认')
            except Exception as exc:
                errors.append(str(exc))
        if errors:
            self.connected = False
            self.error = '停止未完全确认，请使用实体急停：' + '; '.join(errors)
        return not errors

    def connect(self):
        self.connected = False
        if not self.stop():
            raise RuntimeError(self.error)
        self.parameters = {name: self.bus.request(1, index) for name, index in
                           [('站号', 0x4506), ('CAN 波特率 / kbit/s', 0x4507),
                            ('通信超时 / ms', 0x450b), ('超时动作（2=零速）', 0x450c),
                            ('A 轴控制模式（20=CANopen）', 0x2102), ('B 轴控制模式', 0x3102)]}
        if self.parameters['通信超时 / ms'] != 1000 or self.parameters['超时动作（2=零速）'] != 2:
            raise RuntimeError('设备需配置 1000 ms 通信超时与零速保护；界面不自动改写保护参数')
        for node in (1, 2):
            if self.bus.request(node, 0x6061) != 3 or self.bus.request(node, 0x603f):
                raise RuntimeError('请确认两轴均为 PV 速度模式且无报警')
        self.connected = True
        self.error = ''
        self.poll()

    def start(self, values):
        if not self.connected or self.active:
            raise RuntimeError('请先连接，且先停止上一轮运行')
        targets = {node: speed_value(values[str(node)]) for node in (1, 2)}
        try:
            if not self.stop():
                raise RuntimeError(self.error)
            for node in (1, 2):
                if self.bus.request(node, 0x6061) != 3 or self.bus.request(node, 0x603f):
                    raise RuntimeError(f'节点 {node} 模式或报警状态不允许运行')
                self.bus.request(node, 0x60ff, 0, 4)
                if not targets[node]:
                    continue
                self.bus.activate(node)
                for control, expected in ((6, 0x31), (7, 0x33), (15, 0x37)):
                    self.bus.request(node, 0x6040, control)
                    time.sleep(.04)
                    if self.bus.request(node, 0x6041) & 0xff != expected:
                        raise RuntimeError(f'节点 {node} 使能状态不符')
            for node, target in targets.items():
                self.bus.request(node, 0x60ff, target, 4)
                if self.bus.request(node, 0x60ff, signed=True) != target:
                    raise RuntimeError('目标速度读回不一致')
            self.active = True
            self.deadline = time.monotonic() + .8
            self.error = ''
        except Exception:
            self.stop()
            raise

    def poll(self):
        axes = {}
        for node in (1, 2):
            base = 0x5000 + (node-1)*0x100
            axes[str(node)] = {
                'status': self.bus.request(node, 0x6041),
                'rpm': self.bus.request(1, base, signed=True),
                'load': self.bus.request(1, base+2),
                'voltage': self.bus.request(1, base+10),
                'fault': self.bus.request(1, base+18),
                'position': self.bus.request(node, 0x6063, signed=True),
                'target': self.bus.request(node, 0x60ff, signed=True)/10,
            }
        self.axes = axes
        self.updated = time.time()
        if self.active and any(v['fault'] or abs(v['rpm']) > 160 for v in axes.values()):
            raise RuntimeError('报警或速度反馈超出 160 rpm，已触发停止')

    def tick(self):
        with self.lock:
            if self.active and time.monotonic() > self.deadline:
                self.error = '运行按钮释放、页面失联或超时：已停止'
                self.stop()
            if self.connected:
                try:
                    self.poll()
                except Exception as exc:
                    self.error = str(exc)
                    self.connected = False
                    if self.active:
                        self.stop()

    def snapshot(self):
        return dict(connected=self.connected, active=self.active, error=self.error,
                    axes=self.axes, parameters=self.parameters, updated=self.updated,
                    log=list(self.bus.log)[-25:])

def serve():
    Path('/tmp/ackermann-can-review').mkdir(exist_ok=True)
    lockfile = open('/tmp/ackermann-can-review/pcan_motion.lock', 'w')
    fcntl.flock(lockfile, fcntl.LOCK_EX | fcntl.LOCK_NB)
    controller = Controller(Bus())
    steering = Steering()

    class Handler(BaseHTTPRequestHandler):
        def reply(self, value, status=200):
            body = json.dumps(value, ensure_ascii=False).encode()
            self.send_response(status)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == '/api/state':
                with controller.lock:
                    self.reply(dict(controller.snapshot(), pulse=steering.read_pulse()))
            elif self.path == '/':
                body = (ROOT/'index.html').read_text().replace('__TOKEN__', TOKEN).encode()
                self.send_response(200)
                self.send_header('Content-Type', 'text/html; charset=utf-8')
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                self.wfile.write(body)
            else:
                self.reply({'error': 'Not found'}, 404)

        def do_POST(self):
            if self.headers.get('X-Control-Token') != TOKEN:
                return self.reply({'error': 'Invalid control token'}, 403)
            try:
                size = int(self.headers.get('Content-Length', '0'))
                if not 0 < size <= 4096:
                    raise ValueError('Invalid request size')
                data = json.loads(self.rfile.read(size))
                if self.path == '/api/steering':
                    return self.reply(steering.apply(data['pulse']))
                with controller.lock:
                    if self.path == '/api/connect':
                        controller.connect()
                    elif self.path == '/api/start':
                        controller.start(data['values'])
                    elif self.path == '/api/heartbeat':
                        if controller.active:
                            controller.deadline = time.monotonic()+.8
                    elif self.path == '/api/stop':
                        if data.get('all'):
                            try:
                                steering.apply(None)
                            finally:
                                controller.stop()
                        else:
                            controller.stop()
                    else:
                        raise ValueError('Unknown action')
                    self.reply(controller.snapshot())
            except Exception as exc:
                with controller.lock:
                    controller.error = str(exc)
                self.reply({'error': str(exc)}, 400)

        def log_message(self, *_):
            pass

    def monitor():
        while controller.running:
            controller.tick()
            time.sleep(.1)

    def shutdown(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, shutdown)
    threading.Thread(target=monitor, daemon=True).start()
    http = ThreadingHTTPServer(('127.0.0.1', 8765), Handler)
    print('PCAN panel: http://127.0.0.1:8765', flush=True)
    try:
        http.serve_forever()
    finally:
        controller.running = False
        with controller.lock:
            steering.apply(None)
            if controller.connected or controller.active:
                controller.stop()
        http.server_close()

if __name__ == '__main__':
    serve()
