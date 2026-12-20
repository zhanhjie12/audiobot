"""Exercise the actual ASGI entry and both WebSocket routes without a robot."""
import os
import secrets
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from fastapi.testclient import TestClient
from starlette.websockets import WebSocketDisconnect
from uvicorn.importer import import_from_string

import run
from edge_gateway.config import EdgeConfig


class PlatformEntryTest(unittest.TestCase):
    def test_studio_remains_default(self):
        with patch("uvicorn.run") as start:
            run.main([])
            self.assertEqual(start.call_args.args[0], "backend.llm_app:app")

    def test_service_requires_token(self):
        with patch.dict(os.environ, ROBOT_GATEWAY_TOKEN=""), patch("uvicorn.run") as start:
            with self.assertRaises(SystemExit), patch("sys.stderr"):
                run.main(["--mode", "platform", "--require-gateway-token"])
            start.assert_not_called()

    def test_platform_handshake(self):
        token = secrets.token_urlsafe(32)
        with tempfile.TemporaryDirectory() as tmp, patch.dict(
            os.environ, ROBOT_AGENT_DB=str(Path(tmp) / "test.db"),
            ROBOT_GATEWAY_TOKEN=token, ROBOT_AGENT_HOST="0.0.0.0"
        ), patch("uvicorn.run") as start:
            run.main(["--mode", "platform", "--require-gateway-token", "--port", "8001"])
            self.assertEqual(start.call_args.kwargs["host"], "127.0.0.1")
            self.assertEqual(start.call_args.kwargs["port"], 8001)
            with TestClient(import_from_string(start.call_args.args[0])) as client:
                for path in ("/", "/static/js/app.js", "/static/styles.css", "/api/overview"):
                    self.assertEqual(client.get(path).status_code, 200, path)
                self.assertEqual(client.get("/api/health").json()["status"], "ok")
                with self.assertRaises(WebSocketDisconnect) as blocked:
                    with client.websocket_connect("/ws/platform", headers={"origin": "https://example.org"}):
                        self.fail("cross-origin console allowed")
                self.assertEqual(blocked.exception.code, 4403)
                with client.websocket_connect("/ws/platform", headers={"origin": "http://testserver"}) as browser:
                    self.assertEqual(browser.receive_json()["type"], "snapshot")
                path = "/ws/robot/demo-001"
                with self.assertRaises(WebSocketDisconnect) as rejected:
                    with client.websocket_connect(path):
                        self.fail("missing token allowed")
                self.assertEqual(rejected.exception.code, 4401)
                with client.websocket_connect(f"{path}?token={token}") as gateway:
                    gateway.send_json(EdgeConfig(robot_id="demo-001").hello())
                    self.assertEqual(gateway.receive_json()["type"], "hello_ack")
                    gateway.send_json({"type": "heartbeat", "seq": 9})
                    self.assertEqual(gateway.receive_json(), {
                        "type": "message_ack", "received": "heartbeat", "seq": 9,
                    })
