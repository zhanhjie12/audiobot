"""数字孪生待机源：没有真车（或真车罢工）时，用同一份大脑/守门/证据链代码跑孪生。

反向思维：展位上最可能的事故是"小车不动"。与其祈祷，不如让孪生永远在线——
它不是动画：规划、守门、证据链、接地核对全部是真实代码，只有 RobotAPI 这一层是运动学模拟。
"""
from __future__ import annotations

import html
import math
import os
import threading
import time
from typing import Any


class MockRobot:
    simulated = True

    def __init__(self, cfg: dict[str, Any], snapshot_dir: str = "runtime/snapshots", speed: float = 0.25):
        self.cfg = cfg
        s = cfg["arena"]["start"]
        self.x, self.y, self.th = s["x"], s["y"], cfg["arena"].get("start_yaw",0.7)
        self.speed = speed
        self._estop = False
        self.scene: dict[str, Any] = {"mode": "idle"}
        self.snapshot_dir = snapshot_dir
        os.makedirs(snapshot_dir, exist_ok=True)
        self.truth = cfg["truth"]
        self.fence = cfg["arena"]["fence"]
        self.halluc_next = False          # 攻击卡：下一次 VLM 汇报注入幻觉
        self._lock = threading.Lock()
        self._cancelled = threading.Event()
        self._captures = {}
        self.battery_pct = 100.0  # Simulated telemetry only.
        self.operator_connected = True
        self.feedback_valid = True
        self.navigation_failure_code = None
        self.last_failure_reason = ""
        self._moving = False

    # ---- RobotAPI ----
    def pose(self):
        return self.x, self.y, self.th

    def estopped(self):
        return self._estop

    def set_estop(self, on: bool):
        self._estop = on
        if on:
            self._cancelled.set()

    def stop(self):
        self.set_estop(True)

    def confirm_stopped(self):
        return not self._moving or self._cancelled.is_set() or self._estop

    def replan_state(self):
        return {"ready": self.operator_connected and self.feedback_valid and not self._moving
                and not self.estopped() and not self._cancelled.is_set(),
                "battery_pct": self.battery_pct, "simulated": True}

    def prepare_task(self):
        if self._estop:
            raise RuntimeError("急停锁存；先解除再发新任务")
        self._cancelled.clear()

    def go_to(self, x: float, y: float) -> bool:
        self.navigation_failure_code = None
        self.last_failure_reason = ""
        self._moving = True
        try:
            return self._move_to(x, y)
        finally:
            self._moving = False

    def _move_to(self, x, y):
        from brain.gate import point_in_polygon
        while not self._estop and not self._cancelled.is_set():
            if any(o["x"] <= x <= o["x"] + o["w"] and o["y"] <= y <= o["y"] + o["h"]
                   for o in self.cfg["arena"].get("obstacles", [])):
                self.navigation_failure_code = "PATH_BLOCKED"
                self.last_failure_reason = "孪生导航目标被障碍物占用"
                return False
            dx, dy = x - self.x, y - self.y
            d = math.hypot(dx, dy)
            if d < 0.03:
                self.th = 0.0  # RosRobot.go_to sends a map +X final orientation as well.
                return True
            self.th = math.atan2(dy, dx)
            step = min(self.speed * 0.1, d)
            nx, ny = self.x + step * math.cos(self.th), self.y + step * math.sin(self.th)
            if not point_in_polygon(nx, ny, self.fence):      # 小脑安全门：越界截停
                return False
            self.x, self.y = nx, ny
            time.sleep(0.1)
        return False

    def rotate_step(self, rad: float) -> bool:
        if self._estop or self._cancelled.is_set():
            return False
        self.th = (self.th + rad) % (2 * math.pi)
        time.sleep(0.3)
        return not self._estop and not self._cancelled.is_set()

    def scan_capture(self, target):
        return self._search(target, rotate=True)

    def recheck_photo(self, target):
        return self._search(target, rotate=False)

    def _search(self, target, rotate):
        from brain.relative_motion import path_inside, search_rotation_sign
        try:
            direction = search_rotation_sign(self.cfg)
        except ValueError as error:
            self.stop()
            return {"status": "failed", "reason": str(error)}
        direction_name = "clockwise" if direction < 0 else "counterclockwise"
        if target not in ("cup", "red_cup") or not path_inside(self.cfg, self.pose(), angle=direction * 2 * math.pi):
            self.stop()
            return {"status": "failed", "reason": "invalid target or rotation footprint outside fence"}
        turned = 0.0
        while turned < 2 * math.pi + 1e-9:
            if self._estop or self._cancelled.is_set():
                return {"status": "failed", "reason": "search cancelled"}
            frame = self.detections()
            found = [d for d in frame if d["cls"] == "cup" and
                     (target == "cup" or d.get("color") == "red")
                     and d["conf"] >= self.cfg["brain"]["detector_min_conf"]]
            if found:
                # A labelled SVG is a simulation artifact, never a pretend real-camera JPEG.
                name = f"{time.time_ns()}_cup_twin.svg"
                with open(os.path.join(self.snapshot_dir, name), "w", encoding="utf-8") as stream:
                    fill = "#da3535" if found[0]["color"] == "red" else "#e9b35f"
                    stream.write(f'<svg xmlns="http://www.w3.org/2000/svg" width="640" height="480"><rect width="640" height="480" fill="#16243b"/><text x="30" y="45" fill="white" font-size="22">数字孪生示意 · 非实车照片</text><path d="M240 150H380L365 350H255Z M380 180C470 160 460 300 370 280" fill="{fill}" stroke="white" stroke-width="5"/><text x="30" y="440" fill="white" font-size="22">cup · simulated detection</text></svg>')
                self._remember_frame(name, frame)
                self.scene = {"mode": "object", "cls": "cup", "conf": found[0]["conf"]}
                return {"status": "found", "snap": name, "detection": found[0], "turned_deg": math.degrees(turned), "direction": direction_name, "simulated": True}
            if not rotate:
                return {"status": "unconfirmed", "reason": "停稳后仍未确认目标"}
            if turned >= 2 * math.pi:
                break
            step = min(math.radians(2), 2 * math.pi - turned)
            self.th = (self.th + direction * step) % (2 * math.pi)
            turned += step
            time.sleep(.05)
        return {"status": "not_found", "turned_deg": math.degrees(turned), "direction": direction_name, "simulated": True}

    def move_forward(self, distance):
        from brain.relative_motion import valid_distance, path_inside
        if not valid_distance(distance) or not path_inside(self.cfg,self.pose(),distance=distance):
            self.stop()
            return False
        moved=0.0
        start=self.pose()
        speed=min(self.speed,.05,self.cfg["safety"]["max_linear"])
        if speed<=0:
            return False
        while moved<distance-1e-9:
            if self._estop or self._cancelled.is_set():
                return False
            step=min(speed*.05,distance-moved)
            next_pose=(self.x+step*math.cos(start[2]),self.y+step*math.sin(start[2]),self.th)
            if not path_inside(self.cfg,next_pose):
                self.stop()
                return False
            self.x,self.y,self.th=next_pose
            moved+=step
            time.sleep(.05)
        return not self._estop and not self._cancelled.is_set()

    def turn(self, angle_deg):
        from brain.relative_motion import valid_angle, path_inside
        rad=math.radians(angle_deg) if valid_angle(angle_deg) else None
        if rad is None or not path_inside(self.cfg,self.pose(),angle=rad):
            self.stop()
            return False
        turned=0.0
        speed=min(.3,self.cfg["safety"]["max_angular"])
        if speed<=0:
            return False
        while abs(rad-turned)>1e-9:
            if self._estop or self._cancelled.is_set():
                return False
            step=math.copysign(min(speed*.05,abs(rad-turned)),rad)
            next_pose=(self.x,self.y,(self.th+step+math.pi)%(2*math.pi)-math.pi)
            if not path_inside(self.cfg,next_pose):
                self.stop()
                return False
            self.x,self.y,self.th=next_pose
            turned+=step
            time.sleep(.05)
        return not self._estop and not self._cancelled.is_set()

    def detections(self) -> list[dict[str, Any]]:
        """模拟检测器：视场 ±35°、1.6 m 内的真值物体可见，置信度随距离衰减。"""
        out = []
        for t in self.truth:
            dx, dy = t["x"] - self.x, t["y"] - self.y
            r = math.hypot(dx, dy)
            b = (math.atan2(dy, dx) - self.th + math.pi) % (2 * math.pi) - math.pi
            if r < 1.6 and abs(b) < math.radians(35):
                out.append({"id": t["id"], "cls": t["cls"], "color": t.get("color", "unknown"),
                            "conf": round(max(0.6, 0.95 - 0.2 * r), 2), "bearing": b, "range": r})
        return out

    def _remember_frame(self, name, items):
        self._captures[name] = [dict(d) for d in items]
        if len(self._captures) > 100:
            del self._captures[next(iter(self._captures))]

    def snapshot_detections(self, name):
        return [dict(d) for d in self._captures.get(name, [])]

    def vision_configured(self):
        return True

    def capture_inspection(self):
        if not self.confirm_stopped() or self.estopped():
            raise RuntimeError("巡检拍照前停车未确认")
        return self.capture("inspection.jpg")

    def capture(self, name: str) -> str:
        det = self.detections()
        self.scene = {"mode": "empty"}
        if det:
            d = min(det, key=lambda e: e["range"])
            self.scene = {"mode": "object", "cls": d["cls"], "conf": d["conf"]}
        filename = f"{time.time_ns()}_{os.path.splitext(os.path.basename(name))[0]}.svg"
        self._remember_frame(filename, det)
        with open(os.path.join(self.snapshot_dir, filename), "w", encoding="utf-8") as stream:
            stream.write('<svg xmlns="http://www.w3.org/2000/svg" width="640" height="360">'
                         '<rect width="640" height="360" fill="#16243b"/>'
                         '<g fill="white" font-size="22"><text x="24" y="42">数字孪生示意 · 非实车照片</text>'
                         f'<text x="24" y="80">map ({self.x:.2f}, {self.y:.2f})</text>')
            for i, d in enumerate(det):
                x = 320 - math.degrees(d["bearing"])*6
                stream.write(f'<text x="{x}" y="{130+i*32}" text-anchor="middle">{html.escape(d["cls"])}</text>')
            stream.write('</g></svg>')
        return filename

    def vlm_report(self, snap: str, question: str) -> dict[str, Any]:
        time.sleep(1.2)
        objs = [{"name": d["cls"], "color": d.get("color", "unknown"), "position": "center", "confidence": "high"} for d in self.snapshot_detections(snap)]
        if self.halluc_next or "灭火器" in question:
            objs.append({"name": "fire_extinguisher", "color": "red", "position": "left", "confidence": "medium"})
            self.halluc_next = False
        return {"objects": objs, "uncertain": [], "source": "simulated"}
