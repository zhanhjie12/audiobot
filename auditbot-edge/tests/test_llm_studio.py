"""验证语义清单的时间边界、接口隔离与实际发给模型的上下文。"""
import json
import unittest
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from datetime import datetime, timezone
from pathlib import Path
from unittest.mock import patch
from uuid import uuid4

from fastapi.testclient import TestClient
from backend import llm_app as studio


class StudioTests(unittest.TestCase):
    def setUp(self):
        self.folder = Path(__file__).parent / ('llm-test-' + uuid4().hex)
        self.folder.mkdir()
        self.patches = [patch.object(studio, 'MAP_PATH', self.folder / 'map.json'),
                        patch.object(studio.llm_config, 'ENV_PATH', self.folder / '.env'),
                        patch.object(studio, 'runtime_api_key', None),
                        patch.object(studio, 'MODEL_PATH', self.folder / 'model.json'),
                        patch.object(studio, 'settings', dict(studio.settings)),
                        patch.object(studio, 'RULE_PATH', self.folder / 'rules.json')]
        for item in self.patches:
            item.start()
        self.client = TestClient(studio.app)
        self.record = dict(label='cup', x=1, y=2, conf=.8, n_obs=2, last_seen='2026-10-16T00:00:00Z')

    def tearDown(self):
        self.client.close()
        for item in reversed(self.patches):
            item.stop()
        for file in self.folder.iterdir():
            file.unlink()
        self.folder.rmdir()

    def test_freshness_is_recomputed_and_unknown_without_basis(self):
        studio.save_json(studio.MAP_PATH, [dict(self.record, state='fresh', age_s=0)])
        now = datetime(2026, 10, 16, 0, 1, tzinfo=timezone.utc)
        self.assertEqual(studio.get_semantic_map(now)['objects'][0]['state'], 'unknown')
        studio.save_json(studio.RULE_PATH, {'handheld': {'tau_s': 60, 'basis': 'observation'}})
        self.assertEqual(studio.get_semantic_map(now)['objects'][0]['state'], 'fresh')
        self.assertEqual(studio.get_semantic_map(now.replace(second=1))['objects'][0]['state'], 'stale')
        self.assertEqual(studio.get_semantic_map(now.replace(hour=0, minute=0, year=2025))['objects'][0]['state'], 'future')

    def test_invalid_import_does_not_replace_previous_map(self):
        studio.save_json(studio.MAP_PATH, [self.record])
        response = self.client.put('/api/semantic-map', json={'json_text': json.dumps([dict(self.record, conf=2)])})
        self.assertEqual(response.status_code, 422)
        self.assertEqual(studio.get_semantic_map()['objects'][0]['conf'], .8)

    def test_missing_key_and_control_routes(self):
        with patch.dict('os.environ', {'LLM_API_KEY': ''}):
            self.assertEqual(self.client.post('/api/llm/test').status_code, 409)
            self.assertFalse(self.client.get('/api/llm/status').json()['key_present'])
        self.assertEqual(self.client.post('/api/command', json={}).status_code, 404)
        self.assertEqual(self.client.get('/').status_code, 200)

    def test_request_uses_current_file_and_never_executes(self):
        studio.save_json(studio.MAP_PATH, [self.record])
        with patch.object(studio, 'call_model', return_value={'content': 'test', 'elapsed_ms': 1, 'model': 'mock'}) as model:
            response = self.client.post('/api/llm/chat', json={'message': 'find cup'})
            self.assertEqual(response.status_code, 200)
            self.assertFalse(response.json()['executed'])
            context = json.loads(model.call_args.args[0][1]['content'])
            self.assertEqual(context['semantic_map']['objects'][0]['label'], 'cup')
            self.assertEqual(context['instruction'], 'find cup')
            studio.save_json(studio.MAP_PATH, [])
            self.client.post('/api/llm/chat', json={'message': 'find cup'})
            self.assertEqual(json.loads(model.call_args.args[0][1]['content'])['semantic_map']['objects'], [])

    def test_key_is_not_exposed(self):
        with patch.dict('os.environ', {'LLM_API_KEY': 'test-secret-must-not-return'}):
            response = self.client.get('/api/llm/status')
            self.assertNotIn('test-secret-must-not-return', response.text)
            self.assertTrue(response.json()['key_present'])

    def test_key_can_be_saved_without_model_config(self):
        studio.settings.update(base_url='', model='')
        response = self.client.put('/api/llm/key', json={'api_key': 'test-independent-key'})
        self.assertEqual(response.status_code, 200)
        self.assertTrue(response.json()['key_present'])
        self.assertFalse(response.json()['configured'])
        self.assertNotIn('test-independent-key', response.text)
        self.assertFalse(studio.MODEL_PATH.exists())
        self.assertEqual(self.client.put('/api/llm/key', json={'api_key': '  '}).status_code, 422)
        self.assertEqual(studio.active_key(), 'test-independent-key')

    def test_model_config_is_persisted_without_key(self):
        with patch.dict('os.environ', {'LLM_API_KEY': 'secret-not-for-file'}):
            response = self.client.post('/api/llm/config', json={'base_url': 'https://example.test/v1/chat/completions', 'model': 'test-model'})
            self.assertEqual(response.status_code, 200)
            saved = {'base_url': 'https://example.test/v1', 'model': 'test-model'}
            self.assertNotIn('secret-not-for-file', studio.llm_config.ENV_PATH.read_text())
            with patch.dict('os.environ', {}, clear=True):
                self.assertEqual(studio.load_model_settings(), saved)

    def test_import_and_rules_roundtrip(self):
        response = self.client.put('/api/semantic-map', json={'json_text': json.dumps([self.record])})
        self.assertEqual(response.status_code, 200)
        response = self.client.put('/api/semantic-rules', json={'handheld': {'tau_s': 60, 'basis': 'observed'}})
        self.assertEqual(response.status_code, 200)
        self.assertEqual(response.json()['rules']['handheld']['tau_s'], 60)
        self.assertEqual(self.client.get('/api/semantic-map').json()['objects'][0]['label'], 'cup')

    def test_web_key_and_full_http_model_chain(self):
        received = []
        class Provider(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_POST(self):
                received.append((self.path, self.headers.get('Authorization'), json.loads(self.rfile.read(int(self.headers['Content-Length'])))))
                body = json.dumps({'choices': [{'message': {'content': '{"reply":"local provider test"}'}}]}).encode()
                self.send_response(200)
                self.send_header('Content-Type', 'application/json')
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)

        server = ThreadingHTTPServer(('127.0.0.1', 0), Provider)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            response = self.client.post('/api/llm/config', json={'base_url': f'http://127.0.0.1:{server.server_port}/v1', 'model': 'local-test', 'api_key': 'test-only-secret'})
            self.assertEqual(response.status_code, 200)
            self.assertEqual(response.json()['key_source'], 'file')
            self.assertNotIn('test-only-secret', response.text)
            self.assertEqual(studio.llm_config.values()['LLM_API_KEY'], 'test-only-secret')
            studio.save_json(studio.MAP_PATH, [self.record])
            for endpoint, payload in [('/api/llm/test', None), ('/api/llm/chat', {'message': 'find cup'})]:
                result = self.client.post(endpoint, json=payload)
                self.assertEqual(result.status_code, 200, result.text)
                self.assertIn('local provider test', result.json()['content'])
                self.assertFalse(result.json()['executed'])
            self.assertEqual(len(received), 2)
            for path, auth, body in received:
                self.assertEqual(path, '/v1/chat/completions')
                self.assertEqual(auth, 'Bearer test-only-secret')
                self.assertEqual(body['model'], 'local-test')
                self.assertEqual(json.loads(body['messages'][1]['content'])['semantic_map']['objects'][0]['label'], 'cup')
            self.client.post('/api/llm/config', json={'base_url': f'http://127.0.0.1:{server.server_port}/v1', 'model': 'local-test', 'api_key': ''})
            self.assertEqual(studio.active_key(), 'test-only-secret')
            studio.runtime_api_key = None  # 模拟重启，密钥须从文件恢复。
            self.assertEqual(studio.active_key(), 'test-only-secret')
        finally:
            server.shutdown()
            server.server_close()
            thread.join()

    def test_file_update_preserves_other_keys_and_literal_dollar(self):
        studio.llm_config.ENV_PATH.write_text('# comment\nOTHER="keep"\nLLM_API_KEY="old"\n',encoding='utf-8')
        self.client.put('/api/llm/key', json={'api_key': 'key-${LITERAL}-#-end'})
        self.assertEqual(studio.llm_config.values()['LLM_API_KEY'],'key-${LITERAL}-#-end')
        self.assertEqual(studio.llm_config.values()['OTHER'],'keep')
        self.assertIn('# comment',studio.llm_config.ENV_PATH.read_text())
        with patch.object(studio.llm_config, 'save_values', side_effect=OSError):
            self.assertEqual(self.client.put('/api/llm/key',json={'api_key':'replacement'}).status_code,422)
        self.assertEqual(studio.active_key(),'key-${LITERAL}-#-end')


if __name__ == '__main__':
    unittest.main()
