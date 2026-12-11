"""LLM 本地配置：.env 优先，环境变量兜底；原子保存且不输出配置内容。"""
import json
import os
import re
import tempfile
import threading
from pathlib import Path

from dotenv import dotenv_values

ENV_PATH = Path(__file__).resolve().parents[1] / '.env'
LOCK = threading.RLock()
ALLOWED = {'LLM_API_KEY', 'LLM_BASE_URL', 'LLM_MODEL', 'LLM_PROXY_MODE'}


def values():
    if not ENV_PATH.exists():
        return {}
    return dotenv_values(ENV_PATH, encoding='utf-8-sig', interpolate=False)


def configured_value(name, default=''):
    return values().get(name) or os.getenv(name, default)


def save_values(updates):
    """保留其他配置和注释，替换所有同名项；失败时不更新运行时状态。"""
    if not set(updates) <= ALLOWED:
        raise ValueError('不支持的 LLM 配置项')
    with LOCK:
        source = ENV_PATH.read_text(encoding='utf-8-sig') if ENV_PATH.exists() else ''
        lines = []
        for line in source.splitlines():
            match = re.match(r'^\s*(?:export\s+)?([A-Za-z_][A-Za-z_0-9]*)\s*=', line)
            if not match or match[1] not in updates:
                lines.append(line)
        lines.extend(name + '=' + json.dumps(value, ensure_ascii=False) for name, value in updates.items())
        ENV_PATH.parent.mkdir(parents=True, exist_ok=True)
        fd, temporary = tempfile.mkstemp(prefix='.env-', suffix='.tmp', dir=ENV_PATH.parent)
        try:
            with os.fdopen(fd, 'w', encoding='utf-8', newline='\n') as output:
                output.write('\n'.join(lines) + '\n')
                output.flush()
                os.fsync(output.fileno())
            os.replace(temporary, ENV_PATH)
        finally:
            if os.path.exists(temporary):
                os.unlink(temporary)
