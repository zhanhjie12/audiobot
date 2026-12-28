"""No ROS installation or GPU required."""
import os
from types import SimpleNamespace as NS

import pytest

from brain.visual_deadline import VisualDeadline
from vlm.field_check import Streams
from vlm.local import select_engine
from vlm.metrics import stats, summarize


def test_gpu_preference_and_low_memory_fallback(tmp_path, monkeypatch):
    binary = "llama-server.exe" if os.name == "nt" else "llama-server"
    gpu = tmp_path / "engine-vulkan" / binary
    gpu.parent.mkdir()
    gpu.touch()
    output = NS(stdout=b"  Vulkan1: Intel(R) UHD Graphics (8043 MiB, 7385 MiB free)\r\n"
                       b"  Vulkan0: NVIDIA GeForce RTX 4060 Laptop GPU (7956 MiB, 7180 MiB free)\r\n")
    monkeypatch.setattr("vlm.local.subprocess.run", lambda *a, **kw: output)
    assert select_engine(tmp_path, "auto")[:2] == (gpu, "Vulkan0")
    assert select_engine(tmp_path, "cpu")[1] is None
    output.stdout = output.stdout.replace(b"7180", b"2100")
    assert select_engine(tmp_path, "auto")[1] is None
    with pytest.raises(ValueError):
        select_engine(tmp_path, "vulkan")


@pytest.mark.parametrize("limit", [True, None, -1, 0, float("inf"), float("nan"), 121])
def test_deadline_bounds(limit):
    with pytest.raises(ValueError):
        VisualDeadline().configure(limit)


def test_no_optimistic_average_after_failed_case(tmp_path):
    assert stats([300, 100, 200, 500]) == dict(count=4, mean_ms=275, median_ms=250, p95_ms=500, max_ms=500)
    assert stats([]) is None
    report = summarize(tmp_path, [{"passed": False, "decisions": []}], {})
    assert "inference" not in report


def msg(t, frame="camera_optical_frame"):
    return NS(header=NS(stamp=NS(sec=t, nanosec=0), frame_id=frame), data=b"jpeg",
              present=True, percentage=.8)


def test_live_probe_requires_fresh_synchronized_pair():
    streams = Streams({"real": {}})
    streams.image(msg(10))
    streams.image(msg(9))
    streams.detector(msg(10, "wrong_frame"))
    streams.detector(msg(9))
    with pytest.raises(RuntimeError):
        streams.latest(10_100_000_000)
    streams.detector(msg(10))
    assert streams.latest(10_100_000_000) == (10_000_000_000, b"jpeg")
    assert streams.count == 1
    with pytest.raises(RuntimeError):
        streams.latest(12_000_000_000)


def test_probe_rejects_missing_stale_and_low_battery():
    streams = Streams({"real": {}})
    with pytest.raises(RuntimeError):
        streams.battery_pct(10**10)
    battery = msg(10)
    streams.charge(battery)
    assert streams.battery_pct(10**10) == 80
    with pytest.raises(RuntimeError):
        streams.battery_pct(13_000_000_000)
    battery.percentage = .11
    with pytest.raises(RuntimeError):
        streams.battery_pct(10**10)
