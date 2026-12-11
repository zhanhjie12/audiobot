"""转发 Chat Completions 的 SSE；浏览器断开时异步上下文关闭上游连接。"""
import asyncio
import json
import os
import time

import httpx
from backend.llm_config import configured_value


def event(kind, **payload):
    return 'data: ' + json.dumps({'type': kind, **payload}, ensure_ascii=False) + '\n\n'


async def model_events(messages, config):
    start = time.monotonic()
    first_ms = None
    total = 0
    received_text = False
    finished = False
    try:
        # 45 秒为连续无响应超时；总生成时间最多 180 秒。
        async with asyncio.timeout(180):
            async with httpx.AsyncClient(trust_env=configured_value('LLM_PROXY_MODE', 'system') != 'direct',
                                         follow_redirects=False, timeout=httpx.Timeout(45, connect=10)) as client:
                async with client.stream('POST', config['base_url'].rstrip('/') + '/chat/completions',
                                         headers={'Authorization': 'Bearer ' + config['_api_key'], 'Accept': 'text/event-stream'},
                                         json={'model': config['model'], 'messages': messages, 'stream': True,
                                               'temperature': .2, 'max_tokens': 1800}) as response:
                    if response.status_code != 200:
                        yield event('error', detail=f'模型接口返回 HTTP {response.status_code}，请检查地址、密钥、模型与额度')
                        return
                    if 'text/event-stream' not in response.headers.get('content-type', ''):
                        yield event('error', detail='服务商未返回 SSE 流式响应，请确认该模型支持 stream=true；未自动重复请求')
                        return
                    fields = []
                    async for line in response.aiter_lines():
                        total += len(line.encode('utf-8'))
                        if total > 1_000_000:
                            raise ValueError('模型流式响应超过大小限制')
                        if line.startswith('data:'):
                            fields.append(line[5:].lstrip(' '))
                        elif not line and fields:
                            data = '\n'.join(fields)
                            fields = []
                            if data.strip() == '[DONE]':
                                finished = True
                                break
                            try:
                                chunk = json.loads(data)
                                if 'error' in chunk:
                                    raise ValueError()
                                choices = chunk.get('choices', [])
                                if not choices:
                                    continue  # 供应商可能发送单独的 usage 帧。
                                choice = choices[0]
                                token = choice.get('delta', {}).get('content')
                                reason = choice.get('finish_reason')
                                if reason is not None:
                                    if reason != 'stop':
                                        raise ValueError()
                                    finished = True
                                if token is not None and not isinstance(token, str):
                                    raise ValueError()
                            except (TypeError, KeyError, IndexError, AttributeError, ValueError):
                                raise ValueError('模型流式数据异常或输出被截断，已保留收到的部分内容') from None
                            if token:
                                received_text = True
                                if first_ms is None:
                                    first_ms = round((time.monotonic() - start) * 1000)
                                yield event('delta', text=token, first_token_ms=first_ms)
                    if not finished or not received_text:
                        raise ValueError('模型连接提前结束或没有返回正文，已保留收到的部分内容')
        yield event('done', model=config['model'], elapsed_ms=round((time.monotonic() - start) * 1000),
                    first_token_ms=first_ms, executed=False)
    except (httpx.TimeoutException, TimeoutError):
        yield event('error', detail='模型流式请求超时，已保留部分回复；请检查服务商状态或稍后重试')
    except httpx.RequestError:
        yield event('error', detail='模型流式连接失败或中断，请检查网络、代理与证书配置')
    except ValueError as exc:
        yield event('error', detail=str(exc))
