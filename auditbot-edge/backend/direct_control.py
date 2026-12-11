"""树莓派直连底盘：WebSocket → 有期限的速度指令 → USB 串口。

串口由一个线程独占，网络请求不会阻塞串口看门狗。默认 disabled；必须显式配置
serial 模式、设备和访问令牌。遥测/回执/浏览器命令任一过期均持续发送零速度。
此模块不依赖 ROS，不可与 ROS 串口桥同时占用同一设备。
"""
from __future__ import annotations

import asyncio
import hmac
import json
import math
import os
import secrets
import threading
import time
from collections import OrderedDict
from urllib.parse import urlsplit

from fastapi import APIRouter, WebSocket, WebSocketDisconnect


def number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


class DirectController:
    COMMAND_TTL = .35
    TELEMETRY_TTL = .5

    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.lock = threading.RLock()
        self.quit = threading.Event()
        self.thread = None
        self.mode = os.getenv('ROBOT_DIRECT_MODE', 'disabled')
        self.port = os.getenv('ROBOT_SERIAL_PORT', '/dev/ttyACM0')
        self.baud = int(os.getenv('ROBOT_SERIAL_BAUD', '115200'))
        self.token = os.getenv('ROBOT_CONTROL_TOKEN', '')
        self.connected = False
        self.error = '未启用串口控制' if self.mode != 'serial' else '等待串口连接'
        self.owner = None
        self.estop = False
        self.command = (0., 0.)
        self.command_at = -math.inf
        self.telemetry_at = -math.inf
        self.ack_at = -math.inf
        self.telemetry = {}
        self.sent = OrderedDict()
        self.serial_seq = 0
        self.last_ack_seq = None
        self.serial_rtt = None

    def start(self):
        if self.mode != 'serial':
            return
        if len(self.token) < 16:
            self.error = 'ROBOT_CONTROL_TOKEN 至少需要 16 个字符，串口控制未启动'
            return
        if not self.thread:
            self.quit.clear()
            self.thread = threading.Thread(target=self._worker, name='direct-serial', daemon=True)
            self.thread.start()

    def close(self):
        self.stop()
        self.quit.set()
        if self.thread:
            self.thread.join(timeout=2)
            self.thread = None

    def claim(self, owner):
        with self.lock:
            if self.owner is not None and self.owner != owner:
                raise ValueError('另一个页面正在控制小车，请先释放控制权')
            self.owner = owner

    def release(self, owner):
        with self.lock:
            if self.owner == owner:
                self.stop()
                self.owner = None

    def stop(self, latch=False):
        with self.lock:
            self.command = (0., 0.)
            self.command_at = -math.inf
            self.estop = self.estop or latch

    def block_reason(self):
        """须在锁内调用。未知状态一律不能用来证明底盘可运动。"""
        now = self.clock()
        t = self.telemetry
        if self.estop:
            return '软件急停已锁定'
        if not self.connected:
            return self.error or '串口未连接'
        if now - self.telemetry_at > self.TELEMETRY_TTL:
            return '底盘遥测超时'
        if t.get('protocol') != 'direct-v1':
            return '固件尚未支持 direct-v1 控制协议'
        if t.get('hardware_estop') is not False:
            return '硬件急停触发或状态未知'
        if t.get('safety_clear') is not True:
            return '底盘安全门未放行'
        watchdog = t.get('watchdog_ms')
        if not number(watchdog) or not 0 < watchdog <= 500:
            return '固件未确认有效的超时停车机制'
        if now - self.ack_at > self.TELEMETRY_TTL:
            return '串口指令回执超时'
        return None

    def drive(self, owner, vx, wz):
        with self.lock:
            if self.owner != owner:
                raise ValueError('请先取得控制权')
            if not number(vx) or not number(wz) or abs(vx) > .2 or abs(wz) > .6:
                self.stop()
                raise ValueError('速度超出范围：线速度 ±0.2 m/s，角速度 ±0.6 rad/s')
            reason = self.block_reason()
            if reason:
                self.stop()
                raise ValueError(reason)
            self.command = (float(vx), float(wz))
            self.command_at = self.clock()

    def reset(self):
        with self.lock:
            self.stop()
            # 复位不恢复旧速度；仍需收到新的按住指令。
            if self.clock() - self.telemetry_at > self.TELEMETRY_TTL or self.telemetry.get('hardware_estop') is not False:
                raise ValueError('需先恢复新鲜遥测并解除硬件急停')
            self.estop = False

    def packet(self):
        with self.lock:
            if self.block_reason() or self.clock() - self.command_at > self.COMMAND_TTL or self.owner is None:
                self.stop()
            self.serial_seq += 1
            self.sent[self.serial_seq] = self.clock()
            while len(self.sent) > 32:
                self.sent.popitem(last=False)
            return {'T': 1, 'seq': self.serial_seq, 'vx': self.command[0], 'wz': self.command[1],
                    'ttl_ms': 300, 'estop': self.estop}

    def ingest(self, data):
        if not isinstance(data, dict) or data.get('T') != 1001:
            return
        with self.lock:
            # 去除 NaN、无穷和错误类型，缺失的传感器值在 UI 中显示未知。
            result = {key: data.get(key) for key in ('protocol', 'hardware_estop', 'safety_clear', 'watchdog_ms')}
            for key in ('vx', 'wz', 'x', 'y', 'th', 'v', 'battery_pct'):
                result[key] = data.get(key) if number(data.get(key)) else None
            if result['battery_pct'] is not None and not 0 <= result['battery_pct'] <= 100:
                result['battery_pct'] = None
            self.telemetry = result
            self.telemetry_at = self.clock()
            seq = data.get('ack_seq')
            if isinstance(seq, int) and not isinstance(seq, bool) and seq in self.sent:
                self.ack_at = self.clock()
                self.serial_rtt = round((self.ack_at - self.sent[seq]) * 1000)
                self.last_ack_seq = seq
                # 重复回传同一个旧 ACK 不能刷新活性。
                for old in list(self.sent):
                    if old <= seq:
                        del self.sent[old]

    def snapshot(self, owner=None):
        with self.lock:
            age = self.clock() - self.telemetry_at
            reason = self.block_reason()
            return {'type': 'state', 'mode': self.mode, 'serial_connected': self.connected,
                    'ready': reason is None, 'reason': reason, 'estop': self.estop,
                    'owner': 'self' if self.owner is not None and self.owner == owner else 'other' if self.owner else None,
                    'telemetry': dict(self.telemetry), 'telemetry_fresh': age <= self.TELEMETRY_TTL,
                    'telemetry_age_ms': round(age * 1000) if math.isfinite(age) else None,
                    'serial_rtt_ms': self.serial_rtt, 'ack_seq': self.last_ack_seq,
                    'command': list(self.command), 'limits': {'vx': .2, 'wz': .6}}

    def _worker(self):
        try:
            import serial
        except ImportError:
            self.error = '缺少 pyserial，请安装 requirements-edge.txt'
            return
        while not self.quit.is_set():
            device = None
            try:
                device = serial.Serial(self.port, self.baud, timeout=.02, write_timeout=.1)
                with self.lock:
                    self.connected = True
                    self.error = None
                    self.stop()
                    self.telemetry_at = self.ack_at = -math.inf
                    self.sent.clear()
                buffer = bytearray()
                next_send = 0
                while not self.quit.is_set():
                    if self.clock() >= next_send:
                        frame = (json.dumps(self.packet(), separators=(',', ':')) + '\n').encode()
                        if device.write(frame) != len(frame):
                            raise OSError('串口写入不完整')
                        next_send = self.clock() + .1
                    buffer.extend(device.read(1024))
                    while b'\n' in buffer:
                        raw, _, remainder = buffer.partition(b'\n')
                        buffer = bytearray(remainder)
                        try:
                            self.ingest(json.loads(raw))
                        except (ValueError, UnicodeError):
                            pass
                    if len(buffer) > 8192:
                        raise OSError('串口帧超过长度限制')
            except (OSError, serial.SerialException):
                with self.lock:
                    self.error = '串口通信失败，请检查设备路径、权限和占用情况'
            finally:
                with self.lock:
                    self.connected = False
                    self.stop()
                if device:
                    try:
                        device.write((json.dumps(self.packet()) + '\n').encode())
                    except (OSError, serial.SerialException):
                        pass
                    device.close()
            self.quit.wait(1)


controller = DirectController()
router = APIRouter()
simulation_sessions = {}


class DemoController(DirectController):
    """每个模拟连接独享状态；从不打开串口，不复用真实控制器。"""
    def __init__(self):
        super().__init__()
        self.on_manual_stop = None
        self.on_disconnect = None
        self.agent_view = None
        self.mode = 'simulation'
        self.connected = True
        self.error = None
        self.pose = [0., 0., 0.]
        self.tick_at = self.clock()
        self.tick()

    def tick(self):
        now = self.clock()
        dt = min(now - self.tick_at, .2)
        self.tick_at = now
        frame = self.packet()
        vx, wz = frame['vx'], frame['wz']
        self.pose[2] += wz * dt
        self.pose[0] += vx * math.cos(self.pose[2]) * dt
        self.pose[1] += vx * math.sin(self.pose[2]) * dt
        self.ingest({'T': 1001, 'protocol': 'direct-v1', 'ack_seq': frame['seq'],
                     'hardware_estop': False, 'safety_clear': True, 'watchdog_ms': 300,
                     'x': self.pose[0], 'y': self.pose[1], 'th': self.pose[2],
                     'vx': vx, 'wz': wz, 'battery_pct': 80, 'v': 7.6})


@router.get('/connection-info')
async def connection_info():
    # 公开最小启动诊断，不包含令牌、密钥或串口路径。
    return {'mode': controller.mode, 'token_configured': len(controller.token) >= 16,
            'serial_connected': controller.connected,
            'reason': controller.snapshot()['reason'], 'simulation_available': True}


@router.websocket('/ws/demo')
async def demo_socket(ws: WebSocket):
    await direct_socket(ws, demo=True)


@router.websocket('/ws/direct')
async def direct_socket(ws: WebSocket, demo: bool = False):
    # 只允许专用路由启动模拟；查询参数不能改变真实路由的认证行为。
    demo = ws.url.path == '/ws/demo'
    car = DemoController() if demo else controller
    # 浏览器必须来自当前服务，令牌通过第一条消息发送，不放 URL 或日志中。
    origin = ws.headers.get('origin', '')
    if urlsplit(origin).netloc != ws.headers.get('host') or urlsplit(origin).scheme not in ('http', 'https'):
        await ws.close(code=1008)
        return
    await ws.accept()
    owner = secrets.token_hex(12)
    if demo:
        simulation_sessions[owner] = car
    send_lock = asyncio.Lock()
    challenges = OrderedDict()
    task = None

    async def send(data):
        async with send_lock:
            await ws.send_json(data)

    async def publish():
        while True:
            if demo:
                car.tick()
            challenge = secrets.token_hex(8)
            challenges[challenge] = time.monotonic()
            while len(challenges) > 8:
                challenges.popitem(last=False)
            await send({**car.snapshot(owner), 'challenge': challenge,
                        **({'agent_session': owner, 'agent_task': car.agent_view} if demo else {})})
            await asyncio.sleep(.1)

    try:
        auth = await asyncio.wait_for(ws.receive_json(), timeout=5)
        if not demo and (not isinstance(auth, dict) or not isinstance(auth.get('token'), str) or len(car.token) < 16 or not hmac.compare_digest(auth['token'].encode(), car.token.encode())):
            await send({'type': 'error', 'detail': '控制令牌无效或服务未配置令牌'})
            await ws.close(code=1008)
            return
        task = asyncio.create_task(publish())
        last_seq = -1
        while True:
            text = await asyncio.wait_for(ws.receive_text(), timeout=5)
            if len(text) > 2048:
                break
            try:
                data = json.loads(text)
                if not isinstance(data, dict):
                    raise ValueError('消息须为对象')
                kind = data.get('type')
                if kind == 'ping':
                    await send({'type': 'pong', 'id': data.get('id')})
                    continue
                if kind in ('stop', 'estop'):
                    if demo and car.on_manual_stop:
                        car.on_manual_stop('用户急停' if kind == 'estop' else '用户停车')
                    car.stop(latch=kind == 'estop')
                elif kind == 'release':
                    if demo and car.on_manual_stop:
                        car.on_manual_stop('用户释放控制权')
                    car.release(owner)
                else:
                    seq = data.get('seq')
                    if not isinstance(seq, int) or isinstance(seq, bool) or seq <= last_seq:
                        raise ValueError('指令序号过期或无效')
                    last_seq = seq
                    issued = challenges.get(data.get('challenge', ''))
                    if issued is None or time.monotonic() - issued > .35:
                        raise ValueError('控制消息已过期，请检查网络延迟')
                    if kind == 'claim':
                        car.claim(owner)
                    elif kind == 'drive':
                        car.drive(owner, data.get('vx'), data.get('wz'))
                    elif kind == 'reset':
                        if car.owner != owner:
                            raise ValueError('需先取得控制权')
                        car.reset()
                    else:
                        raise ValueError('未知指令')
                await send({'type': 'accepted', 'command': kind, 'seq': data.get('seq'), 'detail': '模拟器已接收' if demo else '树莓派已接收，实际状态以底盘遥测为准'})
            except (ValueError, TypeError) as exc:
                if car.owner == owner:
                    car.stop()
                detail = str(exc) if isinstance(exc, ValueError) and not isinstance(exc, json.JSONDecodeError) else '消息格式无效'
                await send({'type': 'error', 'detail': '指令未放行：' + detail})
    except (WebSocketDisconnect, TimeoutError, ValueError, RuntimeError):
        pass
    finally:
        if demo:
            if car.on_disconnect:
                car.on_disconnect()
            simulation_sessions.pop(owner, None)
        car.release(owner)
        if task:
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
        try:
            await ws.close()
        except (RuntimeError, WebSocketDisconnect):
            pass
