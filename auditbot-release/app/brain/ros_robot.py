"""Real RobotAPI with fresh feedback, bounded navigation and honest perception."""
from __future__ import annotations
import base64
import copy
import json
import math
from pathlib import Path
import threading
import time
import uuid
from collections import deque

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState, CompressedImage, LaserScan
from std_msgs.msg import Bool, Empty, String, UInt8
from tf2_ros import Buffer, TransformListener
from brain.geometry import rotate_vector, scan_range, scan_match
from brain.navigation_budget import navigation_budget
from brain.replanner import nav_failure_code, usable_charge
from brain.model_api import model_settings
from safety.safety_gate_node import yaw as yaw_from_quat
from safety.diagnostics import localization_issue, tf_issue, stream_issue, reason_issue, issue, describe
try:
    from vision_msgs.msg import Detection2DArray
except ImportError:
    Detection2DArray = None


class FeedbackUnavailable(RuntimeError):
    pass


def safety_failure_reason(state):
    if not state.get("estop"):
        return ""
    diagnostic=state.get("stop_diagnostic")
    if diagnostic:
        return describe(diagnostic)
    reason = state.get("stop_reason") or state.get("block", "")
    names = {"fence": "车身或未来0.5秒预测轨迹触及围栏", "operator_stale": "控制页面心跳中断",
             "motor_stale": "底盘状态反馈过期", "motor_not_ready": "底盘未就绪或存在故障",
             "physical_estop": "实体急停触发", "operator_estop": "操作员请求急停",
             "motor_estop": "底盘急停", "command_stale": "运动指令过期"}
    return names.get(reason, reason)


def navigation_failure_reason(result):
    """Keep Nav2's controller/planner cause instead of discarding it as ABORTED."""
    names = {GoalStatus.STATUS_UNKNOWN: "UNKNOWN", GoalStatus.STATUS_ACCEPTED: "ACCEPTED",
             GoalStatus.STATUS_EXECUTING: "EXECUTING", GoalStatus.STATUS_CANCELING: "CANCELING",
             GoalStatus.STATUS_CANCELED: "CANCELED", GoalStatus.STATUS_ABORTED: "ABORTED"}
    payload = getattr(result, "result", None)
    code = getattr(payload, "error_code", 0)
    message = getattr(payload, "error_msg", "")
    causes = {101: "导航控制器配置无效", 102: "导航坐标变换失败", 103: "导航路径无效",
              104: "控制器等待有效控制超时", 105: "导航进度不足（Failed to make progress）",
              106: "无法生成有效速度控制", 107: "控制器数据等待超时"}
    detail = causes.get(code, "")
    parts = [f"Nav2结果={names.get(result.status, result.status)}"]
    if code:
        parts.append(f"错误码={code}")
    if detail:
        parts.append(detail)
    if message:
        parts.append(str(message))
    return "；".join(parts)


class RosRobot(Node):
    def __init__(self, cfg, snapshot_dir="runtime/snapshots"):
        if not rclpy.ok():
            rclpy.init()
        super().__init__("auditbot_brain")
        self.cfg, self.real = cfg, cfg.get("real", {})
        self.snapshot_dir = snapshot_dir
        Path(snapshot_dir).mkdir(parents=True, exist_ok=True)
        self._pose, self._odom, self._scan, self._jpeg = None, None, None, None
        self._dets, self._motor, self._safety = [], {}, {}
        self._battery = None
        self.navigation_failure_code = None
        self._received, self._stamps = {}, {}
        self._images, self._scans = deque(maxlen=30), deque(maxlen=30)
        self._depth_frames = deque(maxlen=6)
        self._depth_capture = None
        if self.real.get("dense_depth_topic"):
            from sensor_msgs.msg import Image
            self.create_subscription(Image, self.real["dense_depth_topic"],
                                     self._depth_frames.append, qos_profile_sensor_data)
        self._det_image, self._det_stamp, self._captures = None, None, {}
        self._visual_frame = None  # Atomic (source time, receive time, JPEG, 2D detections).
        self._localization_valid = False
        self._localization_diagnostic = reason_issue("localization_unavailable")
        self._pose_diagnostic = None
        self._first_stop_diagnostic = None
        self.last_failure_reason = ""
        self._estop = True
        self._stop_requested = True
        self._release_requested_at = None
        self.scene, self.halluc_next = {"mode": "idle"}, False
        self._cancelled = threading.Event()
        self._goal = None
        self._nav_generation = 0
        self._pending_accepts = set()
        self._unfinished_goals = {}
        self._goal_lock = threading.Lock()
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.cmd_pub = self.create_publisher(Twist, "/nav/cmd_vel", 1)
        self.estop_pub = self.create_publisher(Bool, "/estop", 1)
        self.hb_pub = self.create_publisher(Empty, "/agent/heartbeat", 1)
        self.operator_pub = self.create_publisher(Empty, "/agent/operator_heartbeat", 1)
        self.ev_pub = self.create_publisher(String, "/agent/plan_events", 10)
        self.buzzer_pub = self.create_publisher(UInt8, "/buzzer/beep", 1)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._on_localization, 10)
        self.create_subscription(Odometry, "/odom", self._on_odom, qos_profile_sensor_data)
        self.create_subscription(BatteryState, "/battery_state",
                                 lambda m: self._store("battery", m), qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/scan", lambda m: self._store("scan", m), qos_profile_sensor_data)
        self.create_subscription(CompressedImage, "/image_raw/compressed", lambda m: self._store("image", m), qos_profile_sensor_data)
        self.create_subscription(String, "/motor_status", lambda m: self._on_state("motor", m), qos_profile_sensor_data)
        self.create_subscription(String, "/safety/state", lambda m: self._on_state("safety", m), 10)
        if Detection2DArray:
            self.create_subscription(Detection2DArray, "/detections", self._on_det, 10)
        self.create_timer(.1, lambda: self.hb_pub.publish(Empty()))
        self.create_timer(.05, self._update_pose)
        def spin():
            try:
                rclpy.spin(self)
            except ExternalShutdownException:
                pass
        self._spin = threading.Thread(target=spin, daemon=True)
        self._spin.start()

    def _stamp(self, msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9

    def _store(self, kind, msg):
        self._received[kind], self._stamps[kind] = time.monotonic(), self._stamp(msg)
        if kind == "image":
            self._jpeg = bytes(msg.data)
            self._images.append((self._stamp(msg), self._jpeg))
        else:
            setattr(self, "_" + kind, msg)
            if kind == "scan":
                self._scans.append(msg)

    def _fresh(self, kind, limit):
        age = time.monotonic() - self._received.get(kind, -math.inf)
        source_age = self.get_clock().now().nanoseconds / 1e9 - self._stamps.get(kind, -math.inf)
        return 0 <= age <= limit and -.1 <= source_age <= limit

    def _on_state(self, kind, msg):
        try:
            state = json.loads(msg.data)
            if not isinstance(state, dict):
                return
        except ValueError:
            return
        setattr(self, "_" + kind, state)
        self._received[kind] = time.monotonic()
        if kind == "safety":
            self._estop = state.get("estop", True)
            gate=state.get("stop_diagnostic")
            if self._estop and gate:
                local=getattr(self,"_first_stop_diagnostic",None)
                captured=state.get("stop_snapshot",{}).get("monotonic_s",time.monotonic())
                if not local or (gate["code"] not in ("operator_estop","motor_estop","startup_estop") and captured<local.get("monotonic_s",math.inf)):
                    self._first_stop_diagnostic=copy.deepcopy(gate)
                    self._first_stop_diagnostic["monotonic_s"]=captured
        if self._release_requested_at is not None:
            fresh_ack = all(self._received.get(k, -math.inf) > self._release_requested_at for k in ("motor", "safety"))
            if (fresh_ack and not self._safety.get("estop", True) and not self._motor.get("estop", True)
                and not self._motor.get("key1", True)):
                self._stop_requested = False
                self._release_requested_at = None
                self._first_stop_diagnostic = None
                self.last_failure_reason = ""

    def _on_odom(self, msg):
        if msg.header.frame_id != "odom" or msg.child_frame_id != "base_link":
            return
        self._store("odom", msg)

    def _on_localization(self, msg):
        self._localization_diagnostic=localization_issue(msg,self.get_clock().now().nanoseconds/1e9,self.cfg["safety"])
        self._localization_valid=self._localization_diagnostic is None

    def _update_pose(self):
        if not self._localization_valid:
            return
        try:
            mo = self.buffer.lookup_transform("map", "odom", rclpy.time.Time())
            tf = self.buffer.lookup_transform("map", "base_link", rclpy.time.Time())
            stamp = tf.header.stamp.sec + tf.header.stamp.nanosec / 1e9
            mo_stamp = mo.header.stamp.sec + mo.header.stamp.nanosec / 1e9
            now = self.get_clock().now().nanoseconds / 1e9
            self._pose_diagnostic=tf_issue(now-mo_stamp,now-stamp,.5)
            if self._pose_diagnostic:
                return
            p, q = tf.transform.translation, tf.transform.rotation
            pose = (p.x, p.y, yaw_from_quat(q))
            if all(math.isfinite(v) for v in pose):
                self._pose = pose
                self._received["pose"], self._stamps["pose"] = time.monotonic(), stamp
            else:
                self._pose_diagnostic=issue("pose_invalid","TF位姿无效","map→base_link 位置或朝向包含无效数值","保持急停，检查定位和底盘TF数据。")
        except Exception as error:
            self._pose_diagnostic=issue("tf_unavailable","定位TF不可用",f"map→odom 或 map→base_link 查询失败：{str(error)[:240]}",
                "保持急停，检查AMCL初始化、节点状态和TF连接。")

    def pose(self):
        if self._pose is None or not self._localization_valid or not self._fresh("pose", .5):
            raise FeedbackUnavailable("map pose unavailable or stale")
        return self._pose

    def feedback_diagnostic(self):
        if not self.real.get("mounting_confirmed") or not self.real.get("arena_confirmed"):
            return reason_issue("mounting_unconfirmed" if not self.real.get("mounting_confirmed") else "arena_unconfirmed")
        if not self._fresh("pose", .5) or not self._localization_valid:
            diagnostic=getattr(self,"_localization_diagnostic",None) if not self._localization_valid else getattr(self,"_pose_diagnostic",None)
            return diagnostic or stream_issue("pose",self._received.get("pose"),self._stamps.get("pose"),time.monotonic(),self.get_clock().now().nanoseconds/1e9,.5) or reason_issue("localization_unavailable")
        for name,limit in (("odom",.3),("scan",.5)):
            if not self._fresh(name,limit):
                return stream_issue(name,self._received.get(name),self._stamps.get(name),time.monotonic(),self.get_clock().now().nanoseconds/1e9,limit)
        if time.monotonic() - self._received.get("motor", -math.inf) > 1.5:
            return stream_issue("motor",self._received.get("motor"),None,time.monotonic(),0,1.5)
        if self._motor.get("key1"):
            return reason_issue("physical_estop")
        if not self._motor.get("ready") or self._motor.get("fault") != "none":
            return reason_issue("motor_not_ready",ready=self._motor.get("ready"),fault=self._motor.get("fault"))
        if time.monotonic() - self._received.get("safety", -math.inf) > .3:
            return stream_issue("safety",self._received.get("safety"),None,time.monotonic(),0,.3)
        if not self._safety.get("ready"):
            return self._safety.get("current_diagnostic") or reason_issue(str(self._safety.get("ready_reason","safety_not_ready")))
        return None

    def feedback_reason(self):
        return describe(self.feedback_diagnostic())

    def prepare_task(self):
        if not self.navigation_clear():
            raise FeedbackUnavailable("上次Nav2目标尚未确认结束，不能启动新任务")
        if self.estopped() or self.feedback_reason():
            raise FeedbackUnavailable(self.feedback_reason() or "急停锁存；先解除再发新任务")
        self.last_failure_reason = ""
        self._cancelled.clear()

    def prepare_search(self):
        if self._visual_sample() is None or not self.latest_jpeg():
            raise FeedbackUnavailable("相机或杯子检测器没有新鲜数据；不启动导航或搜索")

    def operator_alive(self):
        self.operator_pub.publish(Empty())

    def note_stop_reason(self, reason, code="task_failure"):
        # The bridge knows why it is stopping before ROS has acknowledged /estop.
        if not getattr(self,"last_failure_reason",""):
            self.last_failure_reason = str(reason)
        if not getattr(self,"_first_stop_diagnostic",None):
            try:
                current=self.feedback_diagnostic() if code=="task_failure" else None
            except Exception:
                # Diagnosis is best effort; it must never interrupt a stop request.
                current=None
            diagnostic=copy.deepcopy(current or reason_issue(code,self.cfg))
            if str(reason) and str(reason) not in diagnostic["detail"]:
                diagnostic["detail"]+="；触发上下文："+str(reason)
            diagnostic["monotonic_s"]=time.monotonic()
            self._first_stop_diagnostic=diagnostic

    def estopped(self):
        return self._stop_requested or self._estop or self._motor.get("estop", True) or self._motor.get("key1", False)

    def stop_status(self):
        current = self.feedback_diagnostic()
        if not current and not self.navigation_clear():
            current = reason_issue("navigation_not_terminated")
        reason=current["code"] if current else ""
        first=getattr(self,"_first_stop_diagnostic",None)
        gate=self._safety.get("stop_diagnostic")
        snapshot=self._safety.get("stop_snapshot",{})
        if gate and gate["code"] not in ("operator_estop","motor_estop","startup_estop") and (not first or snapshot.get("monotonic_s",math.inf)<first.get("monotonic_s",math.inf)):
            first=gate
        first=first or gate
        return {"estop": self.estopped(), "release_ready": not reason,
                "reason": reason, "release_pending": self._release_requested_at is not None,
                "motor_estop": self._motor.get("estop", True),
                "safety_estop": self._safety.get("estop", True),
                "detail": describe(first) or self.last_failure_reason or safety_failure_reason(self._safety),
                "first_stop_reason": first["code"] if first else self._safety.get("stop_reason", ""),
                "first_stop_diagnostic": first, "current_diagnostic": current,
                "recovery": (current or first or {}).get("recovery",""),
                "stop_snapshot": self._safety.get("stop_snapshot", {})}

    def set_estop(self, on):
        if on:
            self._estop = True
            self._stop_requested = True
            self._release_requested_at = None
            self.estop_pub.publish(Bool(data=True))
            self.stop()
            if not getattr(self,"_first_stop_diagnostic",None):
                self.note_stop_reason(getattr(self,"last_failure_reason","") or "收到锁存停车请求")
            return True
        elif not self.navigation_clear():
            self.get_logger().warning("急停解除被拒绝：仍有未结束/未确认接受的导航目标")
            return False
        else:
            self._release_requested_at = time.monotonic()
        # Clear only after the safety gate and MCU have reported actual release.
        self.estop_pub.publish(Bool(data=bool(on)))
        return True

    def navigation_clear(self):
        with self._goal_lock:
            finished = []
            for key, (_, future) in self._unfinished_goals.items():
                if future.done():
                    try:
                        result = future.result()
                        if result.status in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED):
                            finished.append(key)
                    except Exception:
                        pass
            for key in finished:
                del self._unfinished_goals[key]
            clear = not self._pending_accepts and not self._unfinished_goals
            if clear:
                self._goal = None
            return clear

    def zero(self):
        self.cmd_pub.publish(Twist())

    def stop(self):
        self._cancelled.set()
        self.zero()
        with self._goal_lock:
            self._nav_generation += 1
            goals = [h for h, _ in self._unfinished_goals.values()]
            if self._goal is not None and self._goal not in goals:
                goals.append(self._goal)
        for goal in goals:
            try:
                goal.cancel_goal_async()
            except Exception as error:
                self.get_logger().warning(f"导航取消请求失败，急停保持锁存：{type(error).__name__}")

    def _alive(self):
        return not self._cancelled.is_set() and not self.estopped() and not self.feedback_reason()

    def replan_state(self):
        """Require fresh measured SoC and the existing independent MCU safety checks."""
        state = {"ready": False, "battery_pct": None}
        if not self.navigation_clear() or not self._alive():
            return dict(state, reason="未确认导航结束或控制、定位、安全反馈失效")
        motor = self._motor
        if (motor.get("battery_low") is not False or motor.get("battery_error") != 0
                or motor.get("battery_alarm_ready") is not True):
            return dict(state, reason="底盘电池告警或测量不可用")
        battery = self._battery
        if battery is not None and battery.present and self._fresh("battery", 2.0):
            state["battery_pct"] = 100 * battery.percentage
        if not usable_charge(state["battery_pct"]):
            return dict(state, reason="电量低于 15% 或 /battery_state 读数不可用")
        return dict(state, ready=True)

    def _await(self, future, seconds, label="动作"):
        deadline = time.monotonic() + seconds
        while not future.done():
            if not self._alive():
                reason = getattr(self, "last_failure_reason", "") or safety_failure_reason(getattr(self, "_safety", {})) or self.feedback_reason() or "取消请求或急停锁存"
                raise FeedbackUnavailable(f"{label}中止：{reason}")
            if time.monotonic() >= deadline:
                raise FeedbackUnavailable(f"{label}超时（{seconds:g}秒）")
            time.sleep(.02)
        if not self._alive():
            reason = getattr(self, "last_failure_reason", "") or safety_failure_reason(getattr(self, "_safety", {})) or self.feedback_reason() or "取消请求或急停锁存"
            raise FeedbackUnavailable(f"{label}结果返回时已中止：{reason}")
        return future.result()

    def _fail(self, reason):
        try:
            self.note_stop_reason(str(reason))
        except Exception:
            pass  # Stop independently of the diagnostic path.
        self.last_failure_reason = str(reason)
        self.get_logger().error(str(reason))
        self.set_estop(True)
        return False

    def confirm_stopped(self):
        deadline = time.monotonic() + self.real.get("stop_timeout_s", 2)
        quiet_since = None
        while time.monotonic() < deadline:
            if not self._fresh("odom", .3) or self._odom is None:
                return False
            v = self._odom.twist.twist
            values = (v.linear.x, v.linear.y, v.angular.z)
            quiet = all(math.isfinite(a) for a in values) and math.hypot(*values[:2]) < .01 and abs(values[2]) < .02
            if not quiet:
                quiet_since = None
            elif quiet_since is None:
                quiet_since = time.monotonic()
            if quiet_since is not None and time.monotonic() - quiet_since >= .2:
                return True
            time.sleep(.02)
        return False

    def go_to(self, x, y):
        from brain.gate import check_plan
        self.navigation_failure_code = None
        if not check_plan([{"skill": "go_to", "params": {"x": x, "y": y}}], self.cfg).passed:
            return self._fail("navigation target rejected")
        self.last_failure_reason = ""
        succeeded = False
        with self._goal_lock:
            self._nav_generation += 1
            generation = self._nav_generation
            self._goal = None
        try:
            if not self._alive() or not self.nav.wait_for_server(timeout_sec=3):
                raise FeedbackUnavailable("Nav2 unavailable or inputs not ready")
            # The exhibition waypoint does not require a final heading. Point
            # the goal along the approach vector so Nav2 does not spend its
            # progress allowance turning back to map +X at the waypoint.
            start_x, start_y, start_yaw = self.pose()
            distance = math.hypot(float(x) - start_x, float(y) - start_y)
            goal_yaw = math.atan2(float(y) - start_y, float(x) - start_x) if distance > .05 else start_yaw
            heading_error = math.atan2(math.sin(goal_yaw-start_yaw), math.cos(goal_yaw-start_yaw))
            if self.real.get('align_before_navigation') and distance > .15 and abs(heading_error) > .3:
                from brain.relative_motion import path_inside
                if not path_inside(self.cfg, (start_x,start_y,start_yaw), angle=heading_error):
                    raise FeedbackUnavailable('导航前转向的车身轮廓越界')
                self.get_logger().info(f'导航前车头对齐：转动{math.degrees(heading_error):.1f}°，停稳后再提交Nav2目标')
                if not self.rotate_step(heading_error, tolerance=math.radians(5)):
                    raise FeedbackUnavailable(getattr(self,'last_failure_reason','') or '导航前车头对齐失败')
                if not self._alive():
                    raise FeedbackUnavailable('导航前转向后安全反馈失效')
                start_x,start_y,start_yaw = self.pose()
                distance = math.hypot(float(x)-start_x,float(y)-start_y)
                goal_yaw = math.atan2(float(y)-start_y,float(x)-start_x) if distance > .05 else start_yaw
            goal = NavigateToPose.Goal()
            goal.pose = PoseStamped()
            goal.pose.header.frame_id = "map"
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
            goal.pose.pose.orientation.z = math.sin(goal_yaw / 2.0)
            goal.pose.pose.orientation.w = math.cos(goal_yaw / 2.0)
            future = self.nav.send_goal_async(goal)
            with self._goal_lock:
                self._pending_accepts.add(future)
            def accepted_late(f):
                try:
                    handle = f.result()
                except Exception:
                    return
                if handle is not None and handle.accepted:
                    result_future = handle.get_result_async()
                    with self._goal_lock:
                        self._unfinished_goals[id(handle)] = (handle, result_future)
                        self._pending_accepts.discard(f)
                        stale = generation != self._nav_generation or self._cancelled.is_set()
                        if not stale:
                            self._goal = handle
                    if stale:
                        handle.cancel_goal_async()
                else:
                    with self._goal_lock:
                        self._pending_accepts.discard(f)
            future.add_done_callback(accepted_late)
            handle = self._await(future, self.real.get("goal_accept_timeout_s", 5), "导航目标接受")
            if not handle.accepted:
                raise FeedbackUnavailable("Nav2 rejected goal")
            with self._goal_lock:
                self._goal = handle
                if id(handle) not in self._unfinished_goals:
                    self._unfinished_goals[id(handle)] = (handle, handle.get_result_async())
                result_future = self._unfinished_goals[id(handle)][1]
            budget = navigation_budget(self.real, self.cfg["safety"], distance, goal_yaw - start_yaw)
            self.get_logger().info(f"导航执行时间预算：{budget:g}秒；目标距离={distance:.2f}米")
            result = self._await(result_future, budget, "导航执行")
            self.zero()
            if result.status != GoalStatus.STATUS_SUCCEEDED:
                code = nav_failure_code(result.status, GoalStatus.STATUS_ABORTED,
                                        getattr(getattr(result, "result", None), "error_code", None))
                if code and self.navigation_clear() and self._alive() and self.confirm_stopped():
                    if self.replan_state()["ready"]:
                        self.last_failure_reason = navigation_failure_reason(result)
                        self.navigation_failure_code = code
                        return False
                raise FeedbackUnavailable(navigation_failure_reason(result))
            if not self.confirm_stopped():
                raise FeedbackUnavailable("Nav2已到达，但停车速度反馈未确认")
            if not self._alive():
                raise FeedbackUnavailable("Nav2已到达，但实时安全反馈已失效")
            succeeded = True
            return True
        except Exception as error:
            return self._fail(error)
        finally:
            with self._goal_lock:
                handle = self._goal
                if succeeded:
                    self._goal = None
            if not succeeded and handle is not None and not self.navigation_failure_code:
                cancel = handle.cancel_goal_async()
                deadline = time.monotonic() + self.real.get("cancel_timeout_s", 2)
                while not cancel.done() and time.monotonic() < deadline:
                    time.sleep(.02)
                if not cancel.done():
                    self.get_logger().error("Nav2 cancel not acknowledged; MCU stop remains latched")

    def move_forward(self, distance):
        from brain.relative_motion import valid_distance, forward_progress, path_inside
        try:
            if not valid_distance(distance) or not self.navigation_clear() or not self._alive():
                raise FeedbackUnavailable("invalid forward distance, active navigation, or feedback unavailable")
            if not path_inside(self.cfg,self.pose(),distance=distance):
                raise FeedbackUnavailable("forward path crosses footprint fence")
            def odom_pose():
                if self._odom is None or not self._fresh("odom",.3):
                    raise FeedbackUnavailable("forward odometry unavailable")
                msg=self._odom
                p=msg.pose.pose.position
                value=(p.x,p.y,yaw_from_quat(msg.pose.pose.orientation))
                if not all(math.isfinite(v) for v in value):
                    raise FeedbackUnavailable("invalid odometry")
                return value
            start=last=odom_pose()
            speed=min(.05,self.cfg["safety"]["max_linear"])
            if speed<=0:
                raise FeedbackUnavailable("invalid forward speed limit")
            deadline=time.monotonic()+distance/speed+4
            reached=False
            while time.monotonic()<deadline:
                if not self._alive():
                    raise FeedbackUnavailable("forward cancelled or safety feedback lost")
                current=odom_pose()
                moved,lateral,heading=forward_progress(start,current)
                if math.hypot(current[0]-last[0],current[1]-last[1])>.05:
                    raise FeedbackUnavailable("odometry jumped during forward motion")
                last=current
                if moved<-.01 or moved>distance+.01 or abs(lateral)>.03 or abs(heading)>math.radians(5):
                    raise FeedbackUnavailable("forward overshoot, wrong direction or heading drift")
                if distance-moved<=.004:
                    reached=True
                    break
                tw=Twist()
                tw.linear.x=min(speed,max(.01,(distance-moved)*.8))
                self.cmd_pub.publish(tw)
                time.sleep(.05)
            self.zero()
            if not reached or not self.confirm_stopped() or not self._alive():
                raise FeedbackUnavailable("forward timed out or stop not confirmed")
            moved,lateral,heading=forward_progress(start,odom_pose())
            if abs(distance-moved)>.01 or abs(lateral)>.03 or abs(heading)>math.radians(5):
                raise FeedbackUnavailable("forward final feedback outside tolerance")
            return True
        except Exception as error:
            return self._fail(error)
        finally:
            self.zero()

    def turn(self, angle_deg):
        from brain.relative_motion import valid_angle, path_inside
        try:
            if not valid_angle(angle_deg) or not self.navigation_clear() or not self._alive():
                raise FeedbackUnavailable("invalid turn or feedback unavailable")
            rad=math.radians(angle_deg)
            if not path_inside(self.cfg,self.pose(),angle=rad):
                raise FeedbackUnavailable("turn footprint crosses fence")
            return self.rotate_step(rad,tolerance=math.radians(2))
        except Exception as error:
            return self._fail(error)

    def rotate_step(self, rad, tolerance=math.radians(4)):
        from brain.relative_motion import rotation_budget
        if not math.isfinite(rad) or abs(rad) > 2 * math.pi or not self.navigation_clear() or not self._alive() or self._odom is None:
            return self._fail("invalid rotation or feedback unavailable")
        w = min(self.cfg["safety"]["max_angular"], .3)
        budget = rotation_budget(rad, w, tolerance)
        deadline = time.monotonic() + budget
        progress_at, best_error = time.monotonic(), abs(rad)
        turned, last = 0.0, yaw_from_quat(self._odom.pose.pose.orientation)
        target_reached = abs(rad) <= tolerance
        try:
            while not target_reached and time.monotonic() < deadline:
                if not self._alive() or not self._fresh("odom", .3):
                    raise FeedbackUnavailable("rotation feedback lost")
                current = yaw_from_quat(self._odom.pose.pose.orientation)
                turned += math.atan2(math.sin(current - last), math.cos(current - last))
                last = current
                error = rad - turned
                target_reached = abs(error) <= tolerance
                if not target_reached:
                    if abs(error) < best_error-math.radians(1):
                        best_error, progress_at = abs(error), time.monotonic()
                    if time.monotonic()-progress_at > 5:
                        raise FeedbackUnavailable(f"转向停滞：连续5秒未向目标接近1°；已转{math.degrees(turned):.1f}°")
                    tw = Twist()
                    tw.angular.z = math.copysign(min(w, max(.08, abs(error))), error)
                    self.cmd_pub.publish(tw)
                    time.sleep(.05)
            self.zero()
            if not target_reached:
                raise FeedbackUnavailable(f"转向超时（{budget:g}秒）：已转{math.degrees(turned):.1f}°，目标{math.degrees(rad):.1f}°")
            if not self.confirm_stopped():
                raise FeedbackUnavailable("转向已到目标，但停车速度反馈未确认")
            if not self._alive():
                raise FeedbackUnavailable("转向停车后安全反馈失效")
            final = yaw_from_quat(self._odom.pose.pose.orientation)
            turned += math.atan2(math.sin(final - last), math.cos(final - last))
            if abs(rad - turned) > tolerance:
                raise FeedbackUnavailable("rotation postcondition failed")
            return True
        except Exception as error:
            return self._fail(error)
        finally:
            self.zero()

    def scan_capture(self, target):
        """Bounded continuous search; stop on a 2D hit, then photograph a new confirmed frame."""
        from brain.relative_motion import path_inside, search_rotation_sign
        diagnostics = {}
        try:
            direction = search_rotation_sign(self.cfg)
            direction_name = "顺时针" if direction < 0 else "逆时针"
            if target not in ("cup", "red_cup") or not self.navigation_clear() or not self._alive():
                raise FeedbackUnavailable("invalid search target or robot not ready")
            if not path_inside(self.cfg, self.pose(), angle=direction * 2 * math.pi):
                raise FeedbackUnavailable("search rotation footprint crosses fence")
            speed = min(self.cfg["safety"]["max_angular"], self.real.get("search_angular_speed", .15), .3)
            if not math.isfinite(speed) or speed <= 0:
                raise FeedbackUnavailable("invalid search rotation speed")

            def odom_pose():
                if self._odom is None or not self._fresh("odom", .3):
                    raise FeedbackUnavailable("search odometry unavailable")
                message = self._odom
                p = message.pose.pose.position
                result = (p.x, p.y, yaw_from_quat(message.pose.pose.orientation))
                if not all(math.isfinite(v) for v in result):
                    raise FeedbackUnavailable("invalid search odometry")
                return result

            start = odom_pose()
            last, turned = start[2], 0.0
            search_started = last_checked = time.monotonic()
            started = self.get_clock().now().nanoseconds / 1e9
            budget = 2 * math.pi / speed + 4
            deadline = search_started + budget
            found = None
            perception_missing_since = None
            while time.monotonic() < deadline:
                if not self._alive():
                    detail = getattr(self, "feedback_reason", lambda: "")() or "操作员/安全门已取消"
                    raise FeedbackUnavailable(f"搜索被取消：{detail}")
                current_pose = self.pose()
                if not path_inside(self.cfg, current_pose):
                    raise FeedbackUnavailable(
                        f"搜索旋转footprint越界：map({current_pose[0]:.3f},{current_pose[1]:.3f})")
                if not self.latest_jpeg():
                    raise FeedbackUnavailable("搜索时相机画面过期")
                # Always track motion, including while waiting for a detector
                # frame. Otherwise normal deceleration during that wait is
                # incorrectly accumulated into one apparent odometry jump.
                current = odom_pose()
                checked = time.monotonic()
                interval = checked - last_checked
                delta = math.atan2(math.sin(current[2] - last), math.cos(current[2] - last))
                turned += direction * delta
                last, last_checked = current[2], checked
                drift = math.hypot(current[0]-start[0], current[1]-start[1])
                # Permit physically plausible travel across a delayed loop,
                # while retaining the original 0.2-radian minimum jump limit.
                jump_limit = max(.2, self.cfg["safety"]["max_angular"] * interval + math.radians(2))
                diagnostics = {"direction": "clockwise" if direction < 0 else "counterclockwise",
                               "turned_deg": math.degrees(turned), "drift_m": drift,
                               "sample_delta_deg": math.degrees(delta), "sample_interval_s": interval,
                               "jump_limit_deg": math.degrees(jump_limit),
                               "elapsed_s": checked-search_started, "budget_s": budget,
                               "start_odom": list(start), "current_odom": list(current)}
                if abs(delta) > jump_limit:
                    raise FeedbackUnavailable(
                        f"搜索转角跳变：间隔{interval:.3f}秒变化{math.degrees(delta):.1f}°，"
                        f"允许不超过{math.degrees(jump_limit):.1f}°；已{direction_name}转{math.degrees(turned):.1f}°")
                if turned < -.05:
                    raise FeedbackUnavailable(
                        f"搜索转向相反：要求{direction_name}，累计反向{math.degrees(-turned):.1f}°（允许反向抖动2.9°）")
                if turned > 2 * math.pi + .05:
                    raise FeedbackUnavailable(f"搜索转角超过一圈：已{direction_name}转{math.degrees(turned):.1f}°")
                if drift > .03:
                    raise FeedbackUnavailable(
                        f"搜索旋转位置漂移：已偏离旋转起点{drift*100:.1f}厘米，允许不超过3厘米；"
                        f"已{direction_name}转{math.degrees(turned):.1f}°")
                # Reaching a full circle remains a motion limit even if the
                # detector is temporarily late; never command another turn.
                if turned >= 2 * math.pi - .01:
                    found = self._visual_observation(target, started)
                    break
                if self._visual_sample() is None:
                    # Inference is asynchronous. Hold the wheels stopped for a
                    # short gap instead of aborting on one late detector frame.
                    if perception_missing_since is None:
                        perception_missing_since = time.monotonic()
                    self.zero()
                    if time.monotonic() - perception_missing_since > 2.0:
                        raise FeedbackUnavailable("搜索时检测器数据连续超过2秒未更新")
                    time.sleep(.05)
                    continue
                perception_missing_since = None
                found = self._visual_observation(target, started)
                if found:
                    break
                twist = Twist()
                twist.angular.z = direction * min(speed, max(.05, 2 * math.pi - turned))
                self.cmd_pub.publish(twist)
                time.sleep(.05)
            else:
                raise FeedbackUnavailable(
                    f"搜索旋转超时（预算{budget:.1f}秒）：已{direction_name}转{math.degrees(turned):.1f}°，"
                    f"目标360°；位置漂移{diagnostics.get('drift_m', 0)*100:.1f}厘米")

            # This is a normal stop, not a latched emergency stop. Never turn again after a hit.
            self.zero()
            if not self.confirm_stopped() or not self._alive():
                raise FeedbackUnavailable("search stop not confirmed")
            if not found:
                return {"status": "not_found", "turned_deg": math.degrees(turned),
                        "direction": "clockwise" if direction < 0 else "counterclockwise"}
            return self._photo_after_stop(target, start, turned, diagnostics["direction"], found["stamp"])
        except Exception as error:
            self._fail(error)
            return {"status": "failed", "reason": str(error), "search": diagnostics}
        finally:
            self.zero()

    def recheck_photo(self, target):
        if not self.replan_state()["ready"] or not self.confirm_stopped():
            raise FeedbackUnavailable("重新拍照前安全反馈失效")
        pos = self._odom.pose.pose.position
        return self._photo_after_stop(target, (pos.x, pos.y), 0., "stationary", None)

    def _photo_after_stop(self, target, start, turned, direction, trigger_stamp):
        try:
            stopped_at = self.get_clock().now().nanoseconds / 1e9
            photo_deadline = time.monotonic() + min(5, self.real.get("search_photo_timeout_s", 3))
            while time.monotonic() < photo_deadline:
                if not self._alive() or not self._fresh("odom", .3):
                    raise FeedbackUnavailable("search cancelled before photo")
                self.zero()
                observation = self._visual_observation(target, stopped_at)
                if observation:
                    position = self._odom.pose.pose.position
                    p = position.x, position.y
                    if not all(math.isfinite(a) for a in (*p, *start)):
                        raise FeedbackUnavailable("invalid photo odometry")
                    velocity = self._odom.twist.twist
                    if (not all(math.isfinite(v) for v in (velocity.linear.x, velocity.linear.y, velocity.angular.z)) or
                        math.hypot(p[0]-start[0], p[1]-start[1]) > .03 or
                        abs(velocity.angular.z) >= .02 or math.hypot(velocity.linear.x, velocity.linear.y) >= .01):
                        raise FeedbackUnavailable("robot moved before photo")
                    photo = self._save_visual_snapshot(target, observation)
                    return {"status": "found", "snap": photo, "detection": observation["detection"],
                            "source_stamp": observation["stamp"], "trigger_stamp": trigger_stamp,
                            "turned_deg": math.degrees(turned),
                            "direction": direction}
                time.sleep(.05)
            reason = "停车后未在新画面中确认杯子，未保存杯子照片"
            if (self._visual_sample() is not None and self.latest_jpeg()
                    and getattr(self, "_battery", None) is not None
                    and self.replan_state()["ready"] and self.confirm_stopped()):
                return {"status": "unconfirmed", "reason": reason}
            raise FeedbackUnavailable(reason)
        finally:
            self.zero()

    def _visual_sample(self):
        sample = self._visual_frame
        if sample is None:
            return None
        stamp, received, _, _ = sample
        limit = self.real.get("detection_timeout_s", 1)
        if (0 <= time.monotonic() - received <= limit and
            -.1 <= self.get_clock().now().nanoseconds / 1e9 - stamp <= limit):
            return sample
        return None

    def _visual_observation(self, target, not_before):
        sample = self._visual_sample()
        if sample is None or sample[0] <= not_before:
            return None
        matches = [d for d in sample[3] if d["cls"] == "cup"
                   and (target == "cup" or (target == "red_cup" and d.get("color") == "red"))
                   and d["conf"] >= self.cfg["brain"]["detector_min_conf"]]
        if not matches:
            return None
        return {"stamp": sample[0], "jpg": sample[2], "detections": sample[3],
                "detection": dict(max(matches, key=lambda d: d["conf"]))}

    def _save_visual_snapshot(self, target, observation):
        fname = f"{time.time_ns()}_{uuid.uuid4().hex[:6]}_{target}.jpg"
        (Path(self.snapshot_dir) / fname).write_bytes(observation["jpg"])
        self._captures[fname] = [{**d, "source_stamp": observation["stamp"]}
                                 for d in observation["detections"]]
        if len(self._captures) > 100:
            del self._captures[next(iter(self._captures))]
        return fname

    def _on_visual_det(self, msg):
        """Keep 2D evidence separate from range/map landmarks. No camera calibration is claimed."""
        if msg.header.frame_id != "camera_optical_frame" or not self._fresh("image", self.real.get("image_timeout_s", 1)):
            return
        stamp = self._stamp(msg)
        if not -.1 <= self.get_clock().now().nanoseconds / 1e9 - stamp <= self.real.get("detection_timeout_s", 1):
            return
        previous = self._visual_frame
        if previous is not None and stamp <= previous[0]:
            return
        image = min(list(self._images), key=lambda item: abs(item[0] - stamp), default=None)
        if image is None or image[0] != stamp:
            return
        import cv2
        import numpy as np
        frame = cv2.imdecode(np.frombuffer(image[1], np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            return
        height, width = frame.shape[:2]
        detections = []
        for det in msg.detections:
            if not det.results:
                continue
            best = max(det.results, key=lambda r: r.hypothesis.score)
            cls = self.real.get("class_names", {}).get(str(best.hypothesis.class_id))
            conf = float(best.hypothesis.score)
            cx, cy, w, h = det.bbox.center.position.x, det.bbox.center.position.y, det.bbox.size_x, det.bbox.size_y
            if (cls is None or not all(math.isfinite(v) for v in (conf, cx, cy, w, h)) or
                not 0 <= conf <= 1 or w <= 0 or h <= 0 or
                cx-w/2 < 0 or cy-h/2 < 0 or cx+w/2 > width or cy+h/2 > height):
                continue
            item = {"cls": cls, "conf": conf, "image_width": width, "image_height": height,
                    "bbox": {"cx": cx, "cy": cy, "w": w, "h": h}}
            if cls == "cup":
                # Use the central crop in the same frame, separately on trigger and confirmation.
                crop = frame[int(cy-h*.3):int(cy+h*.3), int(cx-w*.3):int(cx+w*.3)]
                if min(crop.shape[:2]) >= 8:
                    hue, sat, val = cv2.split(cv2.cvtColor(crop, cv2.COLOR_BGR2HSV))
                    red = ((hue <= 10) | (hue >= 170)) & (sat >= 90) & (val >= 60)
                    item["red_fraction"] = float(red.mean())
                    if item["red_fraction"] >= .35:
                        item["color"] = "red"
            for hit in getattr(self, "_dets", ()):
                if (hit.get("source_stamp") == stamp and hit.get("center") == (cx, cy)
                        and hit.get("cls") == cls and hit.get("conf") == conf):
                    item.update({k: hit[k] for k in ("map_x", "map_y", "range", "bearing")})
                    if "camera_ray" in hit:
                        item.update(camera_ray=hit["camera_ray"], camera_origin=hit["camera_origin"])
                    break
            detections.append(item)
        self._visual_frame = (stamp, time.monotonic(), image[1], tuple(detections))

    def _range_at(self, bearing):
        if not self.real.get("vision_calibrated") or not self._fresh("scan", .5) or self._scan is None:
            return None
        try:
            tf = self.buffer.lookup_transform("base_link", self._scan.header.frame_id, rclpy.time.Time())
            t, q = tf.transform.translation, tf.transform.rotation
            return scan_range(self._scan, bearing, (t.x, t.y, t.z), (q.x, q.y, q.z, q.w))
        except Exception:
            return None

    def _on_det(self, msg):
        # Publish the complete same-stamp frame after optional scan fusion.
        self._dets = []
        try:
            self._project_detections(msg)
        finally:
            self._on_visual_det(msg)

    def _project_detections(self, msg):
        if not self.real.get("vision_calibrated") or not self._fresh("image", self.real.get("image_timeout_s", 1)):
            return
        now = self.get_clock().now().nanoseconds / 1e9
        if not -.1 <= now - self._stamp(msg) <= self.real.get("detection_timeout_s", 1):
            return
        image = min(list(self._images), key=lambda item: abs(item[0] - self._stamp(msg)), default=None)
        scan = min(list(self._scans), key=lambda item: abs(self._stamp(item) - self._stamp(msg)), default=None)
        if image is None or image[0] != self._stamp(msg) or scan is None or abs(self._stamp(scan) - self._stamp(msg)) > .15:
            return
        k = self.real.get("camera_intrinsics", {})
        if not all(isinstance(k.get(n), (float, int)) and math.isfinite(k[n]) for n in ("fx", "fy", "cx", "cy")) or min(k["fx"], k["fy"]) <= 0:
            return
        import cv2
        import numpy as np
        image_frame = cv2.imdecode(np.frombuffer(image[1], np.uint8), cv2.IMREAD_COLOR)
        if image_frame is None or image_frame.shape[:2] != (k.get("height"), k.get("width")):
            return
        try:
            tf = self.buffer.lookup_transform("base_link", "camera_optical_frame", rclpy.time.Time())
            q = tf.transform.rotation
            out = []
            for d in msg.detections:
                if not d.results:
                    continue
                best = max(d.results, key=lambda r: r.hypothesis.score)
                cls = self.real.get("class_names", {}).get(str(best.hypothesis.class_id))
                conf = float(best.hypothesis.score)
                if cls is None or not math.isfinite(conf) or not 0 <= conf <= 1:
                    continue
                cx, cy = d.bbox.center.position.x, d.bbox.center.position.y
                distortion = self.real.get("camera_intrinsics", {}).get("distortion")
                if not isinstance(distortion, list) or not all(math.isfinite(v) for v in distortion):
                    continue
                camera_matrix = np.array([[k["fx"], 0, k["cx"]], [0, k["fy"], k["cy"]], [0, 0, 1]], dtype=float)
                uv = cv2.undistortPoints(np.array([[[cx, cy]]], dtype=float), camera_matrix, np.array(distortion, dtype=float))[0, 0]
                vector = rotate_vector((q.x, q.y, q.z, q.w), (float(uv[0]), float(uv[1]), 1))
                if not all(math.isfinite(v) for v in vector) or math.hypot(*vector[:2]) < 1e-6:
                    continue
                bearing = math.atan2(vector[1], vector[0])
                if not self._fresh("scan", .5) or self._scan is None:
                    continue
                laser_tf = self.buffer.lookup_transform("base_link", scan.header.frame_id, rclpy.time.Time())
                lt, lq = laser_tf.transform.translation, laser_tf.transform.rotation
                ct = tf.transform.translation
                match = scan_match(scan, bearing, (lt.x, lt.y, lt.z),
                                   (lq.x, lq.y, lq.z, lq.w), (ct.x, ct.y, ct.z))
                if match is not None:
                    map_tf = self.buffer.lookup_transform("map", "base_link", rclpy.time.Time.from_msg(msg.header.stamp))
                    pos, orientation = map_tf.transform.translation, map_tf.transform.rotation
                    angle = yaw_from_quat(orientation) + match[1]
                    rotation = (orientation.x, orientation.y, orientation.z, orientation.w)
                    offset = rotate_vector(rotation, (ct.x, ct.y, ct.z))
                    origin = [pos.x+offset[0], pos.y+offset[1], pos.z+offset[2]]
                    out.append({"cls": cls, "conf": conf, "bearing": match[1], "range": match[0],
                                "camera_origin": origin, "camera_ray": rotate_vector(rotation, vector),
                                "source_stamp": self._stamp(msg), "center": (cx, cy),
                                "map_x": pos.x + match[0] * math.cos(angle), "map_y": pos.y + match[0] * math.sin(angle)})
            self._dets = out
            self._received["detections"], self._stamps["detections"] = time.monotonic(), self._stamp(msg)
            self._det_image, self._det_stamp = image[1], image[0]
        except Exception as error:
            self.get_logger().warning(f"perception unavailable: {type(error).__name__}")

    def detections(self):
        return list(self._dets) if self._fresh("detections", self.real.get("detection_timeout_s", 1)) else []

    def latest_jpeg(self):
        return self._jpeg if self._fresh("image", self.real.get("image_timeout_s", 1)) else None

    def wait_for_new_frame(self):
        """Do not count an old image as a second observation."""
        start = self.get_clock().now().nanoseconds / 1e9
        deadline = time.monotonic() + self.real.get("detection_timeout_s", 1) + 1
        while time.monotonic() < deadline and self._alive():
            self.zero()
            stamp = self._det_stamp if self.detections() else self._stamps.get("image")
            if stamp is not None and stamp > start and self.latest_jpeg():
                return
            time.sleep(.05)
        raise FeedbackUnavailable("复拍未收到新帧，停止任务")

    def capture_inspection(self):
        """Bind the post-stop JPEG and detector output before waiting for the VLM."""
        if not self.confirm_stopped() or not self._alive():
            raise FeedbackUnavailable("巡检拍照前停车未确认")
        after = self.get_clock().now().nanoseconds / 1e9
        deadline = time.monotonic() + self.real.get("detection_timeout_s", 1) + 1
        while time.monotonic() < deadline and self._alive():
            self.zero()
            sample = self._visual_sample()
            if sample and sample[0] > after and self.latest_jpeg():
                snap = self._save_visual_snapshot("inspection", {
                    "stamp": sample[0], "jpg": sample[2], "detections": sample[3]})
                self._inspection_frame = (snap, sample[0])
                if self.real.get("dense_depth_topic"):
                    self._bind_depth(snap, sample[0])
                return snap
            time.sleep(.05)
        raise FeedbackUnavailable("未收到停车后的同帧图片与检测结果")

    def _bind_depth(self, snap, stamp):
        try:
            from .rgbd import record_ros
            msg = next((m for m in tuple(self._depth_frames)
                        if abs(self._stamp(m)-stamp) <= 1e-6), None)
            if msg is None:
                raise ValueError("缺少同步配准深度图")
            tf = self.buffer.lookup_transform("map", "camera_optical_frame",
                                              rclpy.time.Time.from_msg(msg.header.stamp))
            record = record_ros(self.snapshot_dir, snap, msg, stamp, tf.transform, self.real)
        except Exception as exc:
            self.get_logger().warning(f"跳过当前深度帧 {type(exc).__name__}: {exc}")
            record = {"skipped": type(exc).__name__}
        self._depth_capture = (snap, record)

    def depth_record(self, snap):
        pair = getattr(self, "_depth_capture", None)
        return pair[1] if pair and pair[0] == snap else None

    def inspection_stamp(self, snap):
        # Empty Detection2DArray frames have no individual box to carry the stamp.
        name, stamp = getattr(self, "_inspection_frame", (None, None))
        return stamp if name == snap else None

    def inspection_age(self, snap):
        return self.get_clock().now().nanoseconds / 1e9 - self.inspection_stamp(snap)

    def capture(self, name):
        detections = self.detections()
        jpg = self._det_image if detections else self.latest_jpeg()
        if not jpg:
            raise FeedbackUnavailable("fresh image unavailable; snapshot not created")
        fname = f"{time.time_ns()}_{uuid.uuid4().hex[:6]}_{Path(name).name}"
        (Path(self.snapshot_dir) / fname).write_bytes(jpg)
        self._captures[fname] = detections
        if len(self._captures) > 100:
            del self._captures[next(iter(self._captures))]
        return fname

    def snapshot_detections(self, snap):
        return list(self._captures.get(snap, []))

    def vision_configured(self):
        return bool(model_settings(self.cfg, "vlm").api_key)

    def vlm_report(self, snap, question):
        settings = model_settings(self.cfg, "vlm")
        key = settings.api_key
        path = Path(self.snapshot_dir) / Path(snap).name
        out = {"objects": [], "uncertain": ["无可用视觉模型或照片"], "source": "detector_fallback"}
        if key and path.is_file():
            try:
                import urllib.request
                base = settings.base_url
                body = {**settings.request_options(), "model": settings.model, "temperature": 0,
                        "response_format": {"type": "json_object"}, "messages": [{"role": "user", "content": [
                        {"type": "text", "text": question + '。只输出JSON：{"objects":[{"name":"英文类别"}],"uncertain":[]}'},
                        {"type": "image_url", "image_url": {"url": "data:image/jpeg;base64," + base64.b64encode(path.read_bytes()).decode()}}]}]}
                req = urllib.request.Request(base + "/chat/completions", data=json.dumps(body).encode(),
                    headers={"Content-Type": "application/json", "Authorization": "Bearer " + key})
                with urllib.request.urlopen(req, timeout=settings.timeout_s) as response:
                    choice = json.loads(response.read())["choices"][0]
                    if choice.get("finish_reason", "stop") != "stop":
                        raise ValueError("incomplete VLM report")
                    out = json.loads(choice["message"]["content"])
                if not isinstance(out, dict) or not isinstance(out.get("objects"), list):
                    raise ValueError("invalid VLM report")
                out["source"] = "vlm"
            except Exception as error:
                self.get_logger().warning(f"VLM fallback: {type(error).__name__}")
                out = {"objects": [], "uncertain": ["VLM调用失败"], "source": "unavailable"}
        if self.halluc_next:
            out.setdefault("objects", []).append({"name": "fire_extinguisher", "injected": True})
            out["fault_injected"] = True
            self.halluc_next = False
        return out

    def publish_event(self, event):
        self.ev_pub.publish(String(data=json.dumps(event, ensure_ascii=False)))

    def beep(self, count=2):
        """No motor or e-stop changes; require a fresh firmware acknowledgement."""
        motor = self._motor
        if (type(count) is not int or not 1 <= count <= 3 or
            time.monotonic()-self._received.get("motor", -math.inf) > .5 or
            motor.get("buzzer_api") != 1 or not motor.get("battery_alarm_ready") or
            motor.get("battery_error") != 0 or motor.get("battery_low") or motor.get("beep_busy")):
            return False
        previous = motor.get("beep_requests")
        if type(previous) is not int:
            return False
        self.buzzer_pub.publish(UInt8(data=count))
        deadline = time.monotonic()+1.5
        while time.monotonic() < deadline:
            if (not self._motor.get("battery_alarm_ready") or self._motor.get("battery_error")!=0 or
                self._motor.get("battery_low")):
                return False
            if (self._motor.get("beep_requests") != previous and
                self._motor.get("beep_requests") is not None and not self._motor.get("beep_busy",True) and
                time.monotonic()-self._received.get("motor",-math.inf)<=.5):
                return True
            time.sleep(.02)
        return False

    def health(self):
        return {"mid": self.feedback_reason() or "实时定位/里程计/雷达/安全门已就绪",
                "detail": self.last_failure_reason or safety_failure_reason(self._safety),
                "stem": f"ready={self._motor.get('ready')} estop={self._motor.get('estop')} fault={self._motor.get('fault')} · watchdog=300ms"}

    def close(self):
        self.set_estop(True)
        rclpy.try_shutdown()
        self._spin.join(timeout=2)
        self.destroy_node()
