"""Task inference uses only the configured loopback VLM, never a planner credential."""
import json
from urllib import request

from .core import DEFAULT_QUESTION, NoRedirect, infer, local, prepare


class LocalObserver:
    question = DEFAULT_QUESTION

    def __init__(self, cfg):
        if not local(cfg.base_url):
            raise ValueError("视觉寻物只允许本机模型接口")
        self.cfg = cfg

    def preflight(self):
        headers = {}
        if self.cfg.api_key:
            headers["Authorization"] = "Bearer " + self.cfg.api_key
        req = request.Request(self.cfg.base_url + "/models", headers=headers)
        opener = request.build_opener(request.ProxyHandler({}), NoRedirect())
        with opener.open(req, timeout=4) as reply:
            models = json.loads(reply.read(256 * 1024))["data"]
        if not any(m.get("id") == self.cfg.model for m in models):
            raise RuntimeError("本地视觉模型未就绪或名称不符")

    def observe(self, path):
        record = infer(self.cfg, prepare(path.read_bytes()), self.question)
        result = record.pop("result")
        return {**result, **record, "source": "vlm"}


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
        LocalObserver(settings()).preflight()
    except Exception:
        parser.error("本地模型自检失败，检查回环地址、模型名及授权")
    print("VLM 接口可用，检测器路径已配置。运行时仍需验证相机、同帧检测和底盘反馈。")
