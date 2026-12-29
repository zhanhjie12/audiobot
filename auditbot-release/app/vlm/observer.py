"""Task inference uses only the configured loopback VLM, never a planner credential."""
import json
import io
import os
import time
from urllib import request

from PIL import Image

from .core import DEFAULT_QUESTION, NoRedirect, infer, local, prepare


class LocalObserver:
    question = DEFAULT_QUESTION

    def __init__(self, cfg, phrase=None, *, encoder=None):
        if not local(cfg.base_url):
            raise ValueError("视觉寻物只允许本机模型接口")
        self.cfg = cfg
        self.phrase = phrase
        self.encoder = encoder
        folder = os.getenv("AUDITBOT_REID_DIR")
        if self.encoder is None and folder:
            from .deep import load_encoder
            self.encoder = load_encoder(folder)
        if phrase:
            self.question = phrase

    def for_query(self, phrase):
        return LocalObserver(self.cfg, phrase, encoder=self.encoder)

    def preflight(self):
        if self.phrase and os.getenv("VLM_FORMAT", "json_schema") != "json_schema":
            raise ValueError("目标定位需要 VLM_FORMAT=json_schema")
        headers = {}
        if self.cfg.api_key:
            headers["Authorization"] = "Bearer " + self.cfg.api_key
        req = request.Request(self.cfg.base_url + "/models", headers=headers)
        opener = request.build_opener(request.ProxyHandler({}), NoRedirect())
        with opener.open(req, timeout=4) as reply:
            models = json.loads(reply.read(256 * 1024))["data"]
        if not any(m.get("id") == self.cfg.model for m in models):
            raise RuntimeError("本地视觉模型未就绪或名称不符")

    def observe(self, source):
        raw = source if isinstance(source, bytes) else source.read_bytes()
        if self.phrase:
            from .grounding import locate
            record = locate(self.cfg, prepare(raw), self.phrase, encoder=self.encoder)
        else:
            record = infer(self.cfg, prepare(raw), self.question)
        result = record.pop("result")
        return {**result, **record, "source": "vlm"}

    def warmup(self):
        """Exercise both common vision shapes without sending a recorded/test frame."""
        self.preflight()
        started = time.monotonic()
        for width in (640, 1024):
            buf = io.BytesIO()
            Image.new("RGB", (width, width * 9 // 16), "#808080").save(buf, "JPEG")
            infer(self.cfg, prepare(buf.getvalue()), self.question)
        return round((time.monotonic() - started) * 1000)


if __name__ == "__main__":
    import argparse
    from brain.configuration import load_config
    from .core import settings

    parser = argparse.ArgumentParser(description="检查本机模型服务及检测器配置，不控制底盘")
    parser.add_argument("--config", required=True)
    config = load_config(parser.parse_args().config)
    if not config["real"].get("detector_model"):
        parser.error("视觉寻物需要配置独立检测器 real.detector_model")
    try:
        elapsed = LocalObserver(settings()).warmup()
    except Exception:
        parser.error("本地模型自检失败，检查回环地址、模型名及授权")
    print(f"模型双尺寸预热通过，耗时 {elapsed} ms。运行时仍需验证相机、同帧检测和底盘反馈。")
