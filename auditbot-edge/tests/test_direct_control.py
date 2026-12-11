"""直接底盘控制的失效条件与网络路由测试，不需要电机或串口硬件。"""
import json
import os
import queue
import threading
import time
import types
import unittest
from unittest.mock import patch

from fastapi import FastAPI
from fastapi.testclient import TestClient
from backend import direct_control as direct


class Clock:
    def __init__(self):
        self.now = 100.

    def __call__(self):
        return self.now


class DirectTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        with patch.dict(os.environ, {'ROBOT_DIRECT_MODE': 'disabled'}):
            self.car = direct.DirectController(self.clock)
        self.car.token = 'test-control-token-12345'
        self.car.connected = True
        self.telemetry = dict(T=1001, protocol='direct-v1', hardware_estop=False,
                              safety_clear=True, watchdog_ms=300, vx=0, wz=0)
        self.fresh()
        self.car.claim('owner')

    def fresh(self):
        packet = self.car.packet()
        self.car.ingest(dict(self.telemetry, ack_seq=packet['seq']))

    def test_deadman_clears_command_and_fresh_data_does_not_resume(self):
        self.car.drive('owner', .12, 0)
        self.assertEqual(self.car.packet()['vx'], .12)
        self.clock.now += .36
        self.assertEqual(self.car.packet()['vx'], 0)
        self.fresh()
        self.assertEqual(self.car.packet()['vx'], 0)

    def test_stale_telemetry_and_unknown_safety_block(self):
        for key, value in [('hardware_estop', None), ('hardware_estop', True),
                           ('safety_clear', False), ('watchdog_ms', 1000), ('protocol', 'old')]:
            with self.subTest(key=key, value=value):
                self.fresh()
                self.car.ingest(dict(self.telemetry, **{key: value}))
                with self.assertRaises(ValueError):
                    self.car.drive('owner', .12, 0)
        self.fresh()
        self.clock.now += .6
        with self.assertRaises(ValueError):
            self.car.drive('owner', .12, 0)

    def test_owner_disconnect_stops_and_other_user_cannot_drive(self):
        with self.assertRaises(ValueError):
            self.car.claim('other')
        with self.assertRaises(ValueError):
            self.car.drive('other', .12, 0)
        self.car.drive('owner', .12, 0)
        self.car.release('other')
        self.assertEqual(self.car.command[0], .12)
        self.car.release('owner')
        self.assertEqual(self.car.packet()['vx'], 0)
        self.assertIsNone(self.car.owner)

    def test_estop_latches_and_reset_never_replays_motion(self):
        self.car.drive('owner', .12, 0)
        self.car.stop(latch=True)
        self.assertTrue(self.car.packet()['estop'])
        with self.assertRaises(ValueError):
            self.car.drive('owner', .12, 0)
        self.car.reset()
        self.assertEqual(self.car.packet()['vx'], 0)

    def test_duplicate_ack_cannot_keep_link_alive(self):
        seq = self.car.last_ack_seq
        self.clock.now += .6
        self.car.ingest(dict(self.telemetry, ack_seq=seq))
        self.assertEqual(self.car.block_reason(), '串口指令回执超时')

    def test_invalid_speed_and_sensor_values(self):
        for value in [True, float('nan'), float('inf'), .21, '0.1']:
            with self.assertRaises(ValueError):
                self.car.drive('owner', value, 0)
        self.car.ingest(dict(self.telemetry, battery_pct=120, vx=float('nan')))
        self.assertIsNone(self.car.snapshot()['telemetry']['battery_pct'])
        self.assertIsNone(self.car.snapshot()['telemetry']['vx'])

    def test_websocket_auth_claim_drive_stop_and_disconnect(self):
        self.car.release('owner')
        app = FastAPI()
        app.include_router(direct.router)
        with patch.object(direct, 'controller', self.car), TestClient(app) as client:
            with client.websocket_connect('/ws/direct', headers={'origin': 'http://testserver'}) as ws:
                ws.send_json({'token': self.car.token})
                state = ws.receive_json()
                challenge = state['challenge']
                def reply(kind):
                    for _ in range(20):
                        data = ws.receive_json()
                        if data['type'] == kind:
                            return data
                    self.fail('missing reply')
                ws.send_json({'type': 'claim', 'seq': 1, 'challenge': challenge})
                reply('accepted')
                ws.send_json({'type': 'drive', 'seq': 2, 'challenge': challenge, 'vx': .12, 'wz': 0})
                reply('accepted')
                self.assertEqual(self.car.packet()['vx'], .12)
                ws.send_json({'type': 'drive', 'seq': 2, 'challenge': challenge, 'vx': .12, 'wz': 0})
                reply('error')
                self.assertEqual(self.car.packet()['vx'], 0)
                ws.send_json({'type': 'estop'})
                reply('accepted')
                self.assertTrue(self.car.estop)
            self.assertIsNone(self.car.owner)

    def test_websocket_invalid_auth_and_origin(self):
        app = FastAPI()
        app.include_router(direct.router)
        with patch.object(direct, 'controller', self.car), TestClient(app) as client:
            with client.websocket_connect('/ws/direct', headers={'origin': 'http://testserver'}) as ws:
                ws.send_json({'token': 'wrong'})
                self.assertEqual(ws.receive_json()['type'], 'error')
            from starlette.websockets import WebSocketDisconnect
            with self.assertRaises(WebSocketDisconnect):
                with client.websocket_connect('/ws/direct', headers={'origin': 'http://another-site'}):
                    pass

    def test_serial_worker_roundtrip_and_shutdown_stop(self):
        class FakeSerial:
            def __init__(self):
                self.rx = queue.Queue()
                self.frames = []
                self.moving = threading.Event()
                self.closed = False

            def write(device, raw):
                frame = json.loads(raw)
                device.frames.append(frame)
                if frame['vx']:
                    device.moving.set()
                device.rx.put((json.dumps(dict(self.telemetry, ack_seq=frame['seq'], vx=frame['vx'])) + '\n').encode())
                return len(raw)

            def read(device, size):
                try:
                    return device.rx.get(timeout=.02)
                except queue.Empty:
                    return b''

            def close(device):
                device.closed = True

        device = FakeSerial()
        module = types.SimpleNamespace(Serial=lambda *args, **kwargs: device, SerialException=OSError)
        with patch.dict(os.environ, {'ROBOT_DIRECT_MODE': 'serial', 'ROBOT_CONTROL_TOKEN': self.car.token}), patch.dict('sys.modules', {'serial': module}):
            car = direct.DirectController()
            try:
                car.start()
                deadline = time.monotonic() + 2
                while not car.snapshot()['ready'] and time.monotonic() < deadline:
                    time.sleep(.01)
                self.assertTrue(car.snapshot()['ready'])
                car.claim('browser')
                car.drive('browser', .12, 0)
                self.assertTrue(device.moving.wait(1))
            finally:
                car.close()
            self.assertEqual(device.frames[-1]['vx'], 0)
            self.assertTrue(device.closed)

    def test_onboard_http_api_requires_token(self):
        from backend import llm_app
        self.car.mode = 'serial'
        with patch.object(llm_app, 'controller', self.car):
            client = TestClient(llm_app.app)
            self.assertEqual(client.get('/api/llm/status').status_code, 401)
            self.assertEqual(client.get('/api/llm/status', headers={'Authorization': 'Bearer ' + self.car.token}).status_code, 200)
            self.assertEqual(client.get('/').status_code, 200)
            client.close()

    def test_demo_drive_estop_reset_release_and_real_isolation(self):
        app = FastAPI()
        app.include_router(direct.router)
        original = self.car.snapshot()
        with patch.object(direct, 'controller', self.car), TestClient(app) as client:
            with client.websocket_connect('/ws/demo', headers={'origin': 'http://testserver'}) as ws:
                ws.send_json({})
                state = ws.receive_json()
                self.assertEqual(state['mode'], 'simulation')
                seq = 0

                def command(kind, **kwargs):
                    nonlocal seq, state
                    seq += 1
                    ws.send_json({'type': kind, 'seq': seq, 'challenge': state['challenge'], **kwargs})
                    for _ in range(30):
                        result = ws.receive_json()
                        if result['type'] == 'state':
                            state = result
                        elif result['type'] in ('accepted', 'error'):
                            return result
                    self.fail('missing acknowledgment')

                def next_state():
                    nonlocal state
                    while True:
                        data = ws.receive_json()
                        if data['type'] == 'state':
                            state = data
                            return data

                self.assertEqual(command('claim')['type'], 'accepted')
                self.assertEqual(command('drive', vx=.12, wz=0)['type'], 'accepted')
                moved = next_state()
                self.assertGreater(moved['telemetry']['x'], 0)
                self.assertEqual(moved['telemetry']['vx'], .12)
                command('estop')
                stopped = next_state()
                self.assertTrue(stopped['estop'])
                self.assertEqual(stopped['telemetry']['vx'], 0)
                self.assertEqual(command('drive', vx=.12, wz=0)['type'], 'error')
                self.assertEqual(command('reset')['type'], 'accepted')
                stopped = next_state()
                self.assertFalse(stopped['estop'])
                self.assertEqual(stopped['telemetry']['vx'], 0)
                command('release')
                self.assertIsNone(next_state()['owner'])
        self.assertEqual(self.car.snapshot(), original)

    def test_demo_query_cannot_bypass_real_auth(self):
        app = FastAPI()
        app.include_router(direct.router)
        with patch.object(direct, 'controller', self.car), TestClient(app) as client:
            with client.websocket_connect('/ws/direct?demo=true', headers={'origin': 'http://testserver'}) as ws:
                ws.send_json({})
                self.assertEqual(ws.receive_json()['type'], 'error')


if __name__ == '__main__':
    unittest.main()
