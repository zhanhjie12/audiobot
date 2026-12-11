"""Survey checks, preserving physical corner labels and the measured map frame."""
import math

LABELS = ("A", "B", "C", "D")


def average_clicks(points):
    if len(points) != 3 or any(len(p) != 2 or not all(math.isfinite(v) for v in p) for p in points):
        raise ValueError("每角需要3个有效的二维坐标")
    mean = tuple(sum(p[i] for p in points)/3 for i in (0, 1))
    spread = max(math.dist(p, mean) for p in points)
    if spread > .05:
        raise ValueError("同一角的三次点击相差过大，请重新采这一角")
    return list(mean), spread


def check_survey(corners, home):
    from brain.gate import point_in_polygon
    if len(corners) != 4 or len(home) != 3 or not all(math.isfinite(v) for p in corners for v in p) or not all(math.isfinite(v) for v in home):
        raise ValueError("四角或起点格式错误")
    cross = []
    lengths = []
    for i in range(4):
        p, q, r = corners[i], corners[(i+1)%4], corners[(i+2)%4]
        a = (q[0]-p[0], q[1]-p[1]); b = (r[0]-q[0], r[1]-q[1])
        lengths.append(math.hypot(*a))
        cross.append(a[0]*b[1]-a[1]*b[0])
        if abs(a[0]*b[0]+a[1]*b[1]) > .15*math.hypot(*a)*math.hypot(*b):
            raise ValueError("相邻边不接近直角，请核对角点和编号")
    if not (all(v > 0 for v in cross) or all(v < 0 for v in cross)):
        raise ValueError("四角顺序交叉，请沿边依次点击A、B、C、D")
    if any(not 1.85 <= length <= 2.15 for length in lengths):
        raise ValueError("边长偏离2米超过15厘米，请用卷尺核对场地与地图，不强行拉伸")
    if not point_in_polygon(home[0], home[1], corners):
        raise ValueError("记录的起点不在四角范围内，请核对现场与地图")
    distances = {label: math.dist(home[:2], point) for label, point in zip(LABELS, corners)}
    return {"side_lengths_m": lengths, "home_corner_distances_m": distances,
            "nearest_home_corner": min(distances, key=distances.get),
            "home_yaw_deg": math.degrees(home[2])}
