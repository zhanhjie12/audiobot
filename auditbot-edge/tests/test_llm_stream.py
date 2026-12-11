import asyncio
import json
import unittest
from unittest.mock import patch

import httpx
from backend.llm_stream import model_events


class StreamTests(unittest.IsolatedAsyncioTestCase):
    async def run_stream(self, chunks, status=200, content_type='text/event-stream'):
        original = httpx.AsyncClient
        closed = []
        class Stream(httpx.AsyncByteStream):
            async def __aiter__(self):
                for chunk in chunks:
                    yield chunk
            async def aclose(self):
                closed.append(True)
        async def handle(request):
            body = json.loads(request.content)
            self.assertTrue(body['stream'])
            self.assertEqual(request.headers['authorization'], 'Bearer test-key')
            return httpx.Response(status, headers={'content-type': content_type}, stream=Stream())
        transport = httpx.MockTransport(handle)
        with patch('backend.llm_stream.httpx.AsyncClient', side_effect=lambda **kwargs: original(transport=transport, **kwargs)):
            result = [json.loads(item[6:]) async for item in model_events([], {'base_url':'https://example.test/v1','model':'test','_api_key':'test-key'})]
        self.assertTrue(closed)
        return result

    async def test_split_chinese_and_complete(self):
        data = ('data: '+json.dumps({'choices':[{'delta':{'content':'你好，小车'}}]}, ensure_ascii=False)+'\n\n'+'data: [DONE]\n\n').encode()
        result = await self.run_stream([data[i:i+1] for i in range(len(data))])
        self.assertEqual(result[0]['text'], '你好，小车')
        self.assertEqual(result[-1]['type'], 'done')
        self.assertGreaterEqual(result[-1]['elapsed_ms'], result[0]['first_token_ms'])

    async def test_truncated_stream_is_not_success(self):
        result = await self.run_stream([b'data: {"choices":[{"delta":{"content":"partial"}}]}\n\n'])
        self.assertEqual([x['type'] for x in result], ['delta', 'error'])

    async def test_provider_error_and_non_stream(self):
        for status, kind in [(401,'text/event-stream'),(200,'application/json')]:
            result = await self.run_stream([b'private provider details'], status, kind)
            self.assertEqual(result[0]['type'],'error')
            self.assertNotIn('private provider',str(result))

    async def test_first_delta_arrives_before_provider_finishes_and_cancel_closes(self):
        original = httpx.AsyncClient
        closed = asyncio.Event()
        class Stream(httpx.AsyncByteStream):
            async def __aiter__(self):
                yield b'data: {"choices":[{"delta":{"content":"first"}}]}\n\n'
                await asyncio.Event().wait()
            async def aclose(self):
                closed.set()
        transport = httpx.MockTransport(lambda request:httpx.Response(200,headers={'content-type':'text/event-stream'},stream=Stream()))
        with patch('backend.llm_stream.httpx.AsyncClient', side_effect=lambda **kwargs:original(transport=transport,**kwargs)):
            stream = model_events([], {'base_url':'https://example.test/v1','model':'test','_api_key':'test-key'})
            first = await asyncio.wait_for(anext(stream),1)
            self.assertIn('first',first)
            await stream.aclose()
            await asyncio.wait_for(closed.wait(),1)
