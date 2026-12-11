"""Safety decisions without ROS. All freshness deadlines use monotonic time."""
from __future__ import annotations
import math
import time
import copy
from dataclasses import dataclass
from brain.gate import point_in_polygon, dist_to_polygon_edge
from safety.diagnostics import reason_issue, stream_issue


@dataclass(frozen=True)
class Velocity:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0

    @property
    def moving(self):
        return abs(self.x) + abs(self.y) + abs(self.yaw) > 1e-9


class SafetyPolicy:
    def __init__(self, cfg):
        self.cfg, self.s, self.real = cfg, cfg["safety"], cfg.get("real", {})
        self.estop, self.reason = True, "startup_estop"
        self.command, self.command_t = Velocity(), None
        self.samples, self.motor = {}, {}
        self.pose, self.output_owned = None, False
        self.releasing = False
        self.stop_reason = "startup_estop"
        self.stop_snapshot = {}
        self.diagnostics = {}

    def sample(self, name, now, valid=True, diagnostic=None):
        self.samples[name] = now if valid else None
        if diagnostic:
            self.diagnostics[name] = diagnostic
        else:
            self.diagnostics.pop(name, None)

    def explain(self, reason, now):
        if reason.startswith("reset_refused:"):
            reason=reason.split(":",1)[1]
        if reason.endswith("_stale"):
            name=reason[:-6]
            if name in self.diagnostics:
                return copy.deepcopy(self.diagnostics[name])
            limit={"brain":self.s["heartbeat_timeout_s"],"operator":self.s.get("operator_timeout_s",.5),
                "odom":self.s.get("odom_timeout_s",.3),"scan":self.s.get("scan_timeout_s",.5),
                "pose":self.s.get("pose_timeout_s",.5),"motor":self.s.get("motor_timeout_s",1.5),
                "command":self.s.get("command_timeout_s",.25)}.get(name,.5)
            return stream_issue(name,self.command_t if name=="command" else self.samples.get(name),None,now,0,limit)
        if reason=="motor_not_ready":
            return reason_issue(reason,self.cfg,ready=self.motor.get("ready"),fault=self.motor.get("fault"))
        return reason_issue(reason,self.cfg,pose=self.pose,command={"x":self.command.x,"y":self.command.y,"yaw":self.command.yaw})

    def fresh(self, name, now, limit):
        t = self.samples.get(name)
        return t is not None and 0 <= now - t <= limit

    def prerequisites(self, now, resetting=False):
        if not self.real.get("mounting_confirmed", False):
            return "mounting_unconfirmed"
        if not self.real.get("arena_confirmed", False):
            return "arena_unconfirmed"
        if not self.output_owned:
            return "cmd_vel_has_other_publishers"
        for name, limit in (
            ("brain", self.s["heartbeat_timeout_s"]),
            ("operator", self.s.get("operator_timeout_s", .5)),
            ("odom", self.s.get("odom_timeout_s", .3)),
            ("scan", self.s.get("scan_timeout_s", .5)),
            ("pose", self.s.get("pose_timeout_s", .5)),
            ("motor", self.s.get("motor_timeout_s", 1.5)),
        ):
            if not self.fresh(name, now, limit):
                return f"{name}_stale"
        if not self.pose:
            return "localization_unavailable"
        if not self.motor.get("ready") or self.motor.get("fault") != "none":
            return "motor_not_ready"
        if self.motor.get("key1"):
            return "physical_estop"
        if self.motor.get("estop") and not resetting:
            return "motor_estop"
        if not self.inside(self.pose):
            return "fence"
        return ""

    def inside(self, pose):
        x, y, th = pose
        if not all(math.isfinite(v) for v in pose):
            return False
        half_l = float(self.s.get("footprint_length", .23)) / 2
        half_w = float(self.s.get("footprint_width", .15)) / 2
        margin = float(self.s.get("fence_clearance", .03))
        fence = self.cfg["arena"]["fence"]
        for dx, dy in ((half_l, half_w), (half_l, -half_w), (-half_l, half_w), (-half_l, -half_w)):
            px, py = x + dx * math.cos(th) - dy * math.sin(th), y + dx * math.sin(th) + dy * math.cos(th)
            if not point_in_polygon(px, py, fence) or dist_to_polygon_edge(px, py, fence) < margin:
                return False
        return True

    def predict_inside(self, command):
        if self.pose is None:
            return False
        x, y, th = self.pose
        horizon = float(self.s.get("prediction_s", .5))
        steps = max(1, math.ceil(horizon / .05))
        dt = horizon / steps
        for _ in range(steps):
            mid = th + command.yaw * dt / 2
            x += (command.x * math.cos(mid) - command.y * math.sin(mid)) * dt
            y += (command.x * math.sin(mid) + command.y * math.cos(mid)) * dt
            th += command.yaw * dt
            if not self.inside((x, y, th)):
                return False
        return True

    def latch(self, reason):
        if not self.estop or self.stop_reason == "startup_estop":
            self.stop_reason = reason
            self.stop_snapshot = {"monotonic_s": time.monotonic(), "pose": self.pose,
                "command": {"x": self.command.x, "y": self.command.y, "yaw": self.command.yaw},
                "prediction_s": self.s.get("prediction_s", .5),
                "fence_clearance": self.s.get("fence_clearance", .03)}
            try:
                self.stop_snapshot["diagnostic"] = copy.deepcopy(self.explain(reason,time.monotonic()))
            except Exception:
                # A diagnostic formatting failure must never prevent latching.
                self.stop_snapshot["diagnostic"] = reason_issue(reason)
        self.estop, self.reason = True, reason
        self.releasing = False
        self.command, self.command_t = Velocity(), None

    def reset(self, now):
        reason = self.prerequisites(now, resetting=True)
        if reason:
            self.reason = f"reset_refused:{reason}"
            return False
        self.estop, self.reason = False, "no_command"
        self.stop_reason, self.stop_snapshot = "", {}
        self.releasing = bool(self.motor.get("estop"))
        self.command, self.command_t = Velocity(), None
        return True

    def receive(self, command, now):
        if not all(math.isfinite(v) for v in (command.x, command.y, command.yaw)) or abs(command.y) > 1e-9:
            self.latch("invalid_command")
            return
        if self.estop:
            return
        vmax, wmax = float(self.s["max_linear"]), float(self.s["max_angular"])
        command = Velocity(max(-vmax, min(vmax, command.x)), 0.0,
                           max(-wmax, min(wmax, command.yaw)))
        reason = self.prerequisites(now)
        if command.moving and reason:
            self.latch(reason)
            return
        self.command, self.command_t = command, now

    def evaluate(self, now):
        if self.estop:
            return Velocity(), self.reason
        reason = self.prerequisites(now)
        if reason:
            if reason != "motor_estop" or not self.releasing:
                self.latch(reason)
            return Velocity(), reason
        if self.command_t is None:
            return Velocity(), "no_command"
        if now - self.command_t > self.s.get("command_timeout_s", .25):
            if self.command.moving:
                self.latch("command_stale")
            return Velocity(), "command_stale"
        if not self.predict_inside(self.command):
            self.latch("fence")
            return Velocity(), "fence"
        return self.command, ""
