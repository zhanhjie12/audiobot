"""Keep control checks responsive even if an inference HTTP call blocks."""
from concurrent.futures import Future, wait
import math
import threading
import time


class VisualDeadline:
    def __init__(self):
        # One Mission owns one serial submission path. A timed-out call may still
        # be draining its socket; never queue a new frame behind it.
        self.pending = None

    def configure(self, seconds):
        if self.pending is not None and not self.pending.done():
            raise RuntimeError("上次视觉请求尚未结束，请等待服务空闲")
        if type(seconds) not in (float, int) or not math.isfinite(seconds) or not 0 < seconds <= 120:
            raise ValueError("视觉帧时限无效")
        self.limit = seconds

    def start(self, source_age=0.0):
        if not math.isfinite(source_age) or source_age < -.1:
            raise RuntimeError("相机时钟异常")
        self.start_time = time.monotonic() - max(0, source_age)

    def elapsed(self):
        age = time.monotonic() - self.start_time
        if age >= self.limit:
            raise TimeoutError(f"视觉帧已超过 {self.limit:g} 秒时限，禁止使用迟到结果")
        return age

    def observe(self, observer, path, guard):
        self.configure(self.limit)
        guard()
        self.elapsed()
        result = self.pending = Future()

        def call():
            try:
                result.set_result(observer.observe(path))
            except Exception as exc:
                result.set_exception(exc)

        threading.Thread(target=call, name="vlm-single-frame", daemon=True).start()
        while not result.done():
            wait([result], timeout=min(.05, self.limit - self.elapsed()))
            guard()
        self.elapsed()
        return result.result()
