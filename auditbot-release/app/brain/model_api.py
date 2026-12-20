"""Provider configuration shared by text planning and image reports.

Credentials are read as plain data; no shell sourcing and no secret in repr.
Relative key paths are resolved against this code directory, not the cwd.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import os
from pathlib import Path
import stat

ROOT = Path(__file__).resolve().parents[1]
DEFAULTS = {
    "openai": ("https://api.openai.com/v1", "gpt-4o-mini", "OPENAI_API_KEY"),
    "deepseek": ("https://api.deepseek.com", "deepseek-flash", "DEEPSEEK_API_KEY"),
}


def read_key_file(filename: str) -> str:
    path = Path(filename).expanduser()
    if not path.is_absolute():
        path = ROOT / path
    if not hasattr(os, "O_NOFOLLOW") or not hasattr(os, "getuid"):
        # An absent optional file is valid offline. Never open a file if we
        # cannot enforce the POSIX owner and symlink checks below.
        try:
            path.lstat()
        except FileNotFoundError:
            return ""
        raise ValueError("当前系统不支持安全读取密钥文件，请使用环境变量")
    try:
        fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW)
    except FileNotFoundError:
        return ""
    with os.fdopen(fd, encoding="utf-8") as stream:
        info = os.fstat(stream.fileno())
        if not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o077:
            raise ValueError("模型密钥文件必须属于当前用户且禁止其他用户读写（chmod 600）")
        key = stream.read(4097).strip()
        if len(key) > 4096 or any(c.isspace() for c in key):
            raise ValueError("模型密钥文件应只包含一行密钥")
        return key


@dataclass(frozen=True)
class ModelSettings:
    provider: str
    base_url: str
    model: str
    api_key: str = field(repr=False)
    timeout_s: float = 20
    max_tokens: int = 1024

    def request_options(self) -> dict:
        options = {"max_tokens": self.max_tokens}
        if self.provider == "deepseek":
            options["thinking"] = {"type": "disabled"}
        return options


def model_settings(cfg: dict, role: str = "llm") -> ModelSettings:
    if role not in ("llm", "vlm"):
        raise ValueError("unknown model role")
    brain = cfg.get("brain", {})
    prefix = role.upper()
    provider = os.environ.get(prefix + "_PROVIDER", brain.get(role + "_provider"))
    if role == "vlm" and not provider:
        provider = os.environ.get("LLM_PROVIDER", brain.get("llm_provider", "openai"))
    provider = provider or "openai"
    if provider not in DEFAULTS:
        raise ValueError("模型 provider 必须是 openai 或 deepseek；自定义兼容接口可覆盖 BASE_URL")
    default_base, default_model, provider_key = DEFAULTS[provider]
    inherited = model_settings(cfg) if role == "vlm" else None
    same_provider = inherited is not None and inherited.provider == provider
    base = os.environ.get(prefix + "_BASE_URL") or brain.get(role + "_base_url") or (
        inherited.base_url if same_provider else default_base)
    model = os.environ.get(prefix + "_MODEL") or brain.get(role + "_model") or (
        inherited.model if same_provider else default_model)
    base = str(base).rstrip("/")
    key = os.environ.get(prefix + "_API_KEY")
    filename = os.environ.get(prefix + "_API_KEY_FILE") or brain.get(role + "_key_file")
    if not key and filename:
        key = read_key_file(str(filename))
    if not key:
        key = os.environ.get(provider_key)
    if not key and same_provider and base == inherited.base_url and not filename:
        key = inherited.api_key
    timeout = float(brain.get(role + "_timeout_s", 20 if role == "llm" else 25))
    max_tokens = int(brain.get(role + "_max_tokens", 1024))
    if not 0 < timeout <= 120 or not 0 < max_tokens <= 8192:
        raise ValueError("模型超时或输出长度超出允许范围")
    return ModelSettings(provider, base, str(model), key or "", timeout, max_tokens)
