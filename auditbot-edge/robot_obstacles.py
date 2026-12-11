"""平台仿真与 Mock Gateway 共用的地图实体和二维距离算法。

实体坐标均以米表示，x/y 是实体中心；box 与地图坐标轴平行，circle 由半径描述。
这里只计算机器人定位点到物体表面的距离，不模拟激光雷达，也不执行路径规划。
真实车应单独上报感知实体和传感器距离，不能由一个最近距离虚构出物体位置。
"""

from __future__ import annotations

import math
from copy import deepcopy
from typing import Any


# 固定世界坐标让物体不会随小车移动；布局避开原点、默认地标和到它们的直线路径。
_DEMO_OBSTACLES = [
    {"id": "demo-crate", "label": "纸箱", "shape": "box", "x": -2.1, "y": -1.6, "width": 0.8, "height": 0.65},
    {"id": "demo-column", "label": "圆柱", "shape": "circle", "x": -0.75, "y": 3.5, "radius": 0.32},
    {"id": "demo-barrier", "label": "隔离栏", "shape": "box", "x": 3.65, "y": -0.2, "width": 0.22, "height": 1.15},
    {"id": "demo-cabinet", "label": "设备箱", "shape": "box", "x": 0.45, "y": -2.8, "width": 0.65, "height": 0.8},
]
MAX_OBSTACLES = 100
MAX_COORDINATE_M = 100_000.0
MAX_DIMENSION_M = 10_000.0


def demo_obstacles() -> list[dict[str, Any]]:
    """每个实例获取独立实体列表，避免某辆仿真车修改其他车的数据。"""
    return deepcopy(_DEMO_OBSTACLES)


def _finite_number(value: Any) -> float | None:
    """接受数字或数字字符串，拒绝布尔、NaN、Infinity 和非数值对象。"""
    if isinstance(value, bool) or not isinstance(value, (int, float, str)):
        return None
    try:
        number = float(value)
    except (TypeError, ValueError, OverflowError):
        return None
    return number if math.isfinite(number) else None


def normalize_obstacles(value: Any) -> list[dict[str, Any]]:
    """把设备实体限制为可显示的白名单结构；无效实体丢弃，空列表保持为空。

    数量、坐标与尺寸均设上限，以免过量数据占用地图渲染资源。只读取前 100 项，
    不保留设备传来的额外键；同一帧重复 ID 仅保留第一次有效出现的实体。
    """
    if not isinstance(value, list):
        return []
    result: list[dict[str, Any]] = []
    seen: set[str] = set()
    for index, item in enumerate(value[:MAX_OBSTACLES]):
        if not isinstance(item, dict):
            continue
        shape = item.get("shape")
        if shape not in ("box", "circle"):
            continue
        x, y = _finite_number(item.get("x")), _finite_number(item.get("y"))
        if x is None or y is None or max(abs(x), abs(y)) > MAX_COORDINATE_M:
            continue
        dimensions: dict[str, float] = {}
        for key in (("width", "height") if shape == "box" else ("radius",)):
            dimension = _finite_number(item.get(key))
            if dimension is None or not 0 < dimension <= MAX_DIMENSION_M:
                break
            dimensions[key] = dimension
        else:
            raw_id = item.get("id")
            obstacle_id = raw_id.strip()[:80] if isinstance(raw_id, str) else ""
            obstacle_id = obstacle_id or f"obstacle-{index + 1}"
            if obstacle_id in seen:
                continue
            raw_label = item.get("label")
            label = raw_label.strip()[:80] if isinstance(raw_label, str) else ""
            result.append({
                "id": obstacle_id, "label": label or "障碍物", "shape": shape,
                "x": x, "y": y, **dimensions,
            })
            seen.add(obstacle_id)
    return result


def nearest_obstacle_distance(pose: dict[str, Any], obstacles: list[dict[str, Any]]) -> float | None:
    """返回定位点到最近实体表面的米数；实体内部为 0，无实体或无效位姿为 None。

    输入实体应先经 normalize_obstacles 校验。矩形先沿各轴投影到边界，圆形减去
    半径；因此得到的距离与前端画出的实体尺寸一致，并非到物体中心的距离。
    """
    if not isinstance(pose, dict):
        return None
    x, y = _finite_number(pose.get("x")), _finite_number(pose.get("y"))
    if x is None or y is None or not obstacles:
        return None
    distances = []
    for item in obstacles:
        dx, dy = abs(x - item["x"]), abs(y - item["y"])
        if item["shape"] == "circle":
            distance = max(0.0, math.hypot(dx, dy) - item["radius"])
        else:
            distance = math.hypot(max(0.0, dx - item["width"] / 2), max(0.0, dy - item["height"] / 2))
        distances.append(distance)
    return round(min(distances), 3)
