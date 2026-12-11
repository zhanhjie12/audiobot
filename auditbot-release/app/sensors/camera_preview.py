"""Read-only USB JPEG source, independent of ROS and simulated perception."""
from __future__ import annotations
import threading
import time


class CameraPreview:
    def __init__(self, device: str):
        import cv2
        self.cv2 = cv2
        self.cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            self.cap.release()
            raise RuntimeError("无法打开USB相机；检查连接并关闭其他相机程序")
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._frame = None
        self._received = 0.0
        self._frames = 0
        self._failed = False
        self._worker = threading.Thread(target=self._capture, daemon=True)
        self._worker.start()

    def _capture(self):
        try:
            while not self._stop.is_set():
                ok, frame = self.cap.read()
                if ok and frame is not None:
                    stamp, received = time.time(), time.monotonic()
                    encoded, jpeg = self.cv2.imencode(".jpg", frame, [self.cv2.IMWRITE_JPEG_QUALITY, 75])
                    if encoded:
                        with self._lock:
                            self._frame = (jpeg.tobytes(), stamp)
                            self._received = received
                            self._frames += 1
                self._stop.wait(.2)
        except Exception:
            with self._lock:
                self._failed = True

    def sample(self):
        with self._lock:
            if self._failed or not self._frame or time.monotonic()-self._received > 1:
                return None
            return self._frame

    def health(self):
        with self._lock:
            age = time.monotonic()-self._received if self._received else None
            return {"source":"usb_preview", "connected":not self._failed and age is not None and age<=1,
                    "frames":self._frames, "frame_age_s":round(age,3) if age is not None else None}

    def close(self):
        self._stop.set()
        self._worker.join(timeout=2)
        self.cap.release()
