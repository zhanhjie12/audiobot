"""Dashboard bridge: truthful sensor age and a single operator heartbeat lease."""
from __future__ import annotations
import argparse
from pathlib import Path
import signal
import sys
import threading
import time
from urllib.parse import urlsplit, urlunsplit

import yaml
from flask import Flask, Response, jsonify, request, send_from_directory
from flask_socketio import SocketIO
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from brain.chain import EvidenceChain
from brain.mission import Mission
from brain.planner import Planner
from bridge.lease import OperatorLease
from brain.basic_commands import is_stop_instruction
from safety.diagnostics import describe

CONTROL_MESSAGES = {
    "no_control": "尚未取得控制权，请点击“获取控制权”",
    "spectator": "其他页面正在控制小车；请先关闭那个控制页面",
    "task_busy": "任务正在执行，请先停止任务",
    "operator_stale": "操作员心跳已过期，请点击“获取控制权”后重试",
    "brain_stale": "大脑心跳中断，请检查服务",
    "pose_stale": "定位数据过期，请检查雷达定位",
    "scan_stale": "雷达数据过期，请检查雷达连接",
    "odom_stale": "里程计数据过期，请检查底盘连接",
    "motor_stale": "底盘状态过期，请检查控制板连接",
    "motor_not_ready": "底盘未就绪或存在故障",
    "physical_estop": "底盘实体急停仍按下，请先释放按键",
    "fence": "车身接近或超出围栏，请核对定位和现场位置",
    "cmd_vel_has_other_publishers": "发现其他速度控制程序，请先退出键盘遥控等程序",
    "navigation_not_terminated": "上一次导航尚未确认结束，请等待停车",
    "release_timeout": "未收到安全门和底盘的解除确认，已保持急停",
    "release_cancelled": "解除操作已取消，急停保持锁存",
    "network_simulation": "断流测试正在进行，请等待数据恢复后再获取控制权",
}


def create_runtime(cfg, robot, mode="mock", root=ROOT, camera_preview=None, voice_listener=None,
                   visual_observer=None):
    if camera_preview is not None and mode != "mock":
        raise ValueError("USB预览仅用于孪生模式；实车使用ROS相机")
    root = Path(root)
    app = Flask(__name__, static_folder=None)
    sio = SocketIO(app, async_mode="threading")
    state = {"mode": mode, "online": True, "attack_until": 0.0,
             "camera_source":"usb_preview" if camera_preview else ("simulated" if mode=="mock" else "ros")}
    # Old exhibition profiles may still request a two-second grace period.
    lease = OperatorLease(min(.5, cfg["safety"].get("operator_timeout_s", .5)))
    link_lock = threading.Lock()
    link_offline = False
    stopped = threading.Event()
    runtime_dir = root / "runtime" / mode
    runtime_dir.mkdir(parents=True, exist_ok=True)

    def ui(event, data):
        if event in ("pose", "camera") and time.monotonic() < state["attack_until"]:
            return
        sio.emit(event, data)

    chain = EvidenceChain(str(runtime_dir / "chain.jsonl"), lambda ev: ui("chain", ev))
    mission = Mission(cfg, robot, chain, ui, Planner(cfg, root=str(root)))
    mission.visual_observer = visual_observer
    submit_lock = threading.RLock()
    pending = False
    voice = None
    stop_generation = 0

    def task_busy():
        return pending or mission.busy

    def stop_status():
        if hasattr(robot, "stop_status"):
            return robot.stop_status()
        return {"estop": robot.estopped(), "release_ready": True,
                "release_pending": False, "reason": ""}

    def control_status(sid):
        status = stop_status()
        operator = lease.owns(sid, time.monotonic())
        reason = "no_control" if not operator else "task_busy" if task_busy() else status.get("reason", "")
        detail = status.get("detail", "")
        return {**status, "operator": operator, "busy": task_busy(),
                "control_link": lease.diagnostics(time.monotonic()),
                "release_ready": operator and not task_busy() and status["release_ready"],
                "reason": reason, "detail": detail,
                "message": CONTROL_MESSAGES.get(reason, reason)}

    def refused(sid, reason):
        control=control_status(sid)
        diagnostic=control.get("current_diagnostic")
        message=describe(diagnostic) if diagnostic and reason==diagnostic["code"] else CONTROL_MESSAGES.get(reason, reason)
        return {"ok": False, "reason": reason, "message": message,"control": control}

    def submit(sid, text):
        nonlocal pending
        with submit_lock:
            if not lease.owns(sid,time.monotonic()) or time.monotonic()<state["attack_until"]:
                return {"ok":False,"reason":"no_control_or_busy"}
            if not isinstance(text,str) or not 1<=len(text.strip())<=500:
                return {"ok":False,"reason":"invalid_instruction"}
            if is_stop_instruction(text):
                return {"ok":True,"reason":"stop_requested","confirmed":mission.request_stop()}
            if task_busy():
                return {"ok":False,"reason":"task_busy"}
            pending = True
            online = state["online"]
            def execute():
                nonlocal pending
                try:
                    if lease.owns(sid,time.monotonic()):
                        mission.operator_ready = lambda: (time.monotonic() >= state["attack_until"]
                                                          and lease.owns(sid, time.monotonic()))
                        mission.run(text.strip(),online)
                finally:
                    with submit_lock:
                        pending = False
            threading.Thread(target=execute,daemon=True).start()
            return {"ok":True}

    if voice_listener:
        from voice.control import VoiceControl
        voice = VoiceControl(voice_listener,lease,robot,mode,submit,ui,
            lambda:not task_busy() and time.monotonic()>=state["attack_until"])

    def voice_health():
        return voice.health() if voice else {"available":False,"enabled":False,"phase":"off"}

    def model_status():
        planner = mission.planner
        endpoint = urlsplit(planner.base_url)
        host = endpoint.hostname or ""
        if ":" in host:
            host = "[" + host + "]"
        if endpoint.port:
            host += ":" + str(endpoint.port)
        # Public provenance only: never expose credentials, query tokens or key-file paths.
        public_url = urlunsplit((endpoint.scheme, host, endpoint.path, "", ""))
        return {"provider": planner.settings.provider, "model": planner.model,
                "base_url": public_url, "configured": bool(planner.api_key),
                "online_allowed": state["online"], "last_source": planner.last_source,
                "latency_s": round(planner.last_latency, 2)}
    chain.append("mid", "运行模式", f"数据源={mode}；硬件/定位就绪由实时反馈判断", "info")
    if camera_preview:
        chain.append("mid", "相机预览", "真实USB视频仅用于预览；运动、检测与任务汇报仍为孪生数据", "info")

    @app.route("/")
    def index():
        return send_from_directory(ROOT / "dashboard", "index.html")

    @app.route("/socket.io.min.js")
    def sio_js():
        return send_from_directory(ROOT / "dashboard", "socket.io.min.js")

    @app.route("/screen_awake.js")
    def screen_awake_js():
        return send_from_directory(ROOT / "dashboard", "screen_awake.js")

    @app.route("/live_link.js")
    def live_link_js():
        return send_from_directory(ROOT / "dashboard", "live_link.js")

    @app.route("/semantic_map.js")
    def semantic_map_js():
        return send_from_directory(ROOT / "dashboard", "semantic_map.js")

    @app.route("/camera/latest.jpg")
    def camera_frame():
        # Pull only the newest frame. Video bytes never enter the control socket.
        headers = {"Cache-Control": "no-store"}
        if time.monotonic() < state["attack_until"]:
            return Response(status=503, headers=headers)
        if camera_preview:
            sample = camera_preview.sample()
            jpg, stamp = sample if sample else (None, None)
        elif mode == "ros":
            jpg = robot.latest_jpeg()
            stamp = robot._stamps.get("image")
        else:
            return Response(status=404, headers=headers)
        if not jpg or stamp is None:
            return Response(status=503, headers=headers)
        headers["X-Source-Stamp"] = str(stamp)
        if request.args.get("after") == str(stamp):
            return Response(status=204, headers=headers)
        return Response(jpg, mimetype="image/jpeg", headers=headers)

    @app.route("/chain.jsonl")
    def chain_file():
        return send_from_directory(runtime_dir, "chain.jsonl", as_attachment=True)

    @app.route("/health")
    def health():
        return jsonify(mode=mode, busy=task_busy(), online=state["online"], voice=voice_health(),
                       camera=camera_preview.health() if camera_preview else {"source":state["camera_source"]},
                       llm=model_status(),
                       control_link=lease.diagnostics(time.monotonic()),
                       estop=robot.estopped(), stop_status=stop_status(),
                       health=robot.health() if hasattr(robot, "health") else {"mid": "数字孪生"})

    @app.route("/snapshots/<path:filename>")
    def snapshot_file(filename):
        return send_from_directory(Path(robot.snapshot_dir).resolve(), filename)

    @sio.on("connect")
    def connect(auth=None):
        arena = dict(cfg["arena"])
        arena["visual_agent"] = visual_observer is not None
        arena["freeze_after_s"] = min(.7, cfg.get("exhibit", {}).get("freeze_after_s", .7))
        arena["search_direction"] = cfg.get("real", {}).get("search_direction", "counterclockwise")
        if arena.get("task_focus"):
            real = cfg.get("real", {})
            arena["task_preparation"] = {
                "zone_configured": arena["task_focus"]["zone"] in arena["zones"],
                "camera_calibrated": real.get("vision_calibrated") is True,
                "camera_calibration_required": arena["task_focus"].get("mode") != "scan_capture",
                "detector_configured": bool(real.get("detector_model")),
            }
        sio.emit("arena", arena, to=request.sid)
        if visual_observer is not None:
            sio.emit("visual_memory", mission.memory.display(), to=request.sid)
        sio.emit("model_status", model_status(), to=request.sid)
        sio.emit("feed", {**state, "estop": robot.estopped()}, to=request.sid)
        sio.emit("voice",voice_health(),to=request.sid)
        sio.emit("control", control_status(request.sid), to=request.sid)

    @sio.on("claim")
    def claim(_=None):
        with link_lock:
            return claim_locked()

    def claim_locked():
        nonlocal link_offline
        expire_locked()
        if time.monotonic() < state["attack_until"]:
            return refused(request.sid, "network_simulation")
        if task_busy() and lease.owner != request.sid:
            return refused(request.sid, "task_busy")
        ok = lease.claim(request.sid, time.monotonic())
        if ok and hasattr(robot, "operator_alive"):
            robot.operator_alive()
        if not ok:
            return refused(request.sid, "spectator")
        if link_offline:
            chain.append("safe", "online", "控制端重新接入，保持锁停，需解除并提交新任务", "info",
                         data={"monotonic_s": time.monotonic(), "estop": robot.estopped()})
            link_offline = False
        return {"ok": True, "control": control_status(request.sid)}

    @sio.on("operator_heartbeat")
    def heartbeat(_=None):
        with link_lock:
            expire_locked()
            return heartbeat_locked()

    def heartbeat_locked():
        ok = time.monotonic() >= state["attack_until"] and lease.touch(request.sid, time.monotonic())
        if ok:
            if hasattr(robot, "operator_alive"):
                robot.operator_alive()
        return {"ok": ok, "control": control_status(request.sid)}

    def lose_operator(reason):
        nonlocal stop_generation, link_offline
        stop_generation += 1
        link_offline = True
        lost_at = time.monotonic()
        mission.cancel_pending()
        if hasattr(robot, "note_stop_reason"):
            try:
                robot.note_stop_reason(reason,code="operator_stale")
            except Exception:
                pass
        robot.set_estop(True)
        chain.append("safe", "offline", reason + "；已请求锁停，恢复连接后需重新解除/发任务", "fail",
                     data={"monotonic_s": lost_at, "last_seen_s": lease.last_seen,
                           "stop_requested_s": time.monotonic(), "timeout_s": lease.timeout})
        if voice:
            voice.disable()

    def expire_control():
        with link_lock:
            expire_locked()

    def expire_locked():
        old_owner = lease.owner
        if lease.expire(time.monotonic()):
            gap = lease.diagnostics(time.monotonic())["age_s"]
            lose_operator(f"控制页面心跳中断（间隔{gap:.2f}秒，允许{lease.timeout:g}秒）")
            sio.emit("control", control_status(old_owner), to=old_owner)

    @sio.on("disconnect")
    def disconnect(reason=None):
        app.logger.info("dashboard disconnect: %s", reason)
        with link_lock:
            if lease.release(request.sid):
                lose_operator("控制页面断开连接")

    def owner():
        return lease.owns(request.sid, time.monotonic())

    @sio.on("instruction")
    def instruction(data):
        if not isinstance(data, dict):
            return {"ok": False, "reason": "no_control_or_busy"}
        return submit(request.sid,data.get("text"))

    @sio.on("voice_control")
    def voice_control(data):
        if not voice:
            return {"ok":False,"reason":"voice_unavailable"}
        if not owner() or not isinstance(data,dict) or type(data.get("enabled")) is not bool:
            return {"ok":False,"reason":"no_control_or_invalid"}
        if data["enabled"]:
            return voice.enable(request.sid)
        voice.disable()
        return {"ok":True}

    @sio.on("estop")
    def estop(data):
        nonlocal stop_generation
        if not isinstance(data, dict) or type(data.get("on")) is not bool:
            return {"ok": False, "reason": "invalid_stop"}
        on = data["on"]
        if not on and not owner():
            return refused(request.sid, "no_control")
        if not on and task_busy():
            return refused(request.sid, "task_busy")
        if on:
            stop_generation += 1
            if hasattr(robot,"note_stop_reason"):
                try:
                    robot.note_stop_reason("操作员点击看板紧急停止按钮",code="operator_estop")
                except Exception:
                    pass
        generation = stop_generation
        if not on:
            # A new claim sends the first real operator heartbeat immediately;
            # allow its ROS safety feedback to arrive before checking readiness.
            deadline = time.monotonic() + .3
            while stop_status().get("reason") in ("operator_stale","operator_missing") and owner() and time.monotonic() < deadline:
                sio.sleep(.02)
            status = stop_status()
            if not status["release_ready"]:
                return refused(request.sid, status.get("reason") or "release_timeout")
            if not owner():
                return refused(request.sid, "no_control")
            if generation != stop_generation:
                return refused(request.sid, "release_cancelled")
        accepted = robot.set_estop(on)
        if accepted is False:
            return refused(request.sid, "navigation_not_terminated")
        chain.append("safe", "急停请求", f"{'锁存停止/取消导航' if on else '请求安全门检查后解除；等待底盘反馈'}", "info")
        if on:
            return {"ok": True, "control": control_status(request.sid)}
        deadline = time.monotonic() + 2
        while robot.estopped() and owner() and generation == stop_generation and time.monotonic() < deadline:
            sio.sleep(.02)
        if not robot.estopped() and owner() and generation == stop_generation:
            chain.append("safe", "急停已解除", "安全门和底盘反馈已确认；等待新任务", "ok")
            return {"ok": True, "confirmed": True, "control": control_status(request.sid)}
        reason = "release_cancelled" if generation != stop_generation else "no_control" if not owner() else stop_status().get("reason") or "release_timeout"
        robot.set_estop(True)
        chain.append("safe", "解除急停未完成", CONTROL_MESSAGES.get(reason, reason), "warn")
        return refused(request.sid, reason)

    @sio.on("attack")
    def attack(data):
        if not owner() or not isinstance(data, dict):
            return {"ok": False}
        kind = data.get("kind")
        if kind == "netdrop":
            with link_lock:
                if not lease.release(request.sid):
                    return {"ok": False}
                state["attack_until"] = time.monotonic() + 6
                lose_operator("故障注入：停止操作端心跳与位姿/相机推送6秒")
        elif kind == "halluc":
            robot.halluc_next = True
            chain.append("audit", "故障注入", "下一次汇报注入不存在的物体；不宣称这是模型自然出错", "warn")
        elif kind == "offline":
            state["online"] = not state["online"]
            chain.append("brain", "大脑通道", "在线允许=" + str(state["online"]), "info")
        return {"ok": True}

    @sio.on("reset")
    def reset(_=None):
        if not owner() or task_busy():
            return {"ok": False}
        state["attack_until"] = 0
        return estop({"on": False})

    def pump():
        k = 0
        last_stop_key=None
        while not stopped.wait(.05):
            expire_control()
            if k % 2 == 0:
                try:
                    x, y, th = robot.pose()
                    source = robot._stamps.get("pose") if mode == "ros" else time.time()
                    ui("pose", {"x": x, "y": y, "th": th, "estop": robot.estopped(), "source_stamp": source})
                except RuntimeError:
                    pass
            if k % 4 == 0:
                status=stop_status()
                ui("stop_status",status)
                first=status.get("first_stop_diagnostic")
                key=(first.get("monotonic_s") or status.get("stop_snapshot",{}).get("monotonic_s"),first.get("code")) if first else None
                if status.get("estop") and first and key!=last_stop_key:
                    chain.append("safe","急停诊断",describe(first),"warn",data={"stop_status":status})
                    last_stop_key=key
                if not status.get("estop"):
                    last_stop_key=None
                if mode == "mock" and not camera_preview:
                    ui("camera", {"scene": robot.scene, "source_stamp": time.time(), "source":"simulated"})
            if k % 10 == 0:
                ui("feed", {**state, "estop": robot.estopped()})
            if k % 20 == 0:
                ui("model_status", model_status())
                ui("health", robot.health() if hasattr(robot, "health") else {"stem": "孪生数据", "mid": "孪生环境"})
                ui("voice",voice_health())
            k += 1

    return app, sio, {"state": state, "lease": lease, "mission": mission, "chain": chain,
                      "stop": stopped, "pump": pump, "voice":voice}


def main():
    parser = argparse.ArgumentParser()
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--mock", action="store_true")
    modes.add_argument("--ros", action="store_true")
    parser.add_argument("--config", default=str(ROOT / "brain/config.yaml"))
    parser.add_argument("--host", help="默认0.0.0.0；真实USB预览仅允许127.0.0.1")
    parser.add_argument("--port", type=int, default=5000)
    parser.add_argument("--speed", type=float, default=.25)
    parser.add_argument("--vlm-agent", action="store_true", help="启用 ROS 同帧视觉寻物，只使用本机 VLM 服务")
    parser.add_argument("--camera-preview", action="store_true", help="孪生看板显示真实USB视频；不改变模拟感知与运动，仅本机监听")
    parser.add_argument("--camera-device", help="USB视频设备；默认读取配置real.camera_device")
    parser.add_argument("--voice",action="store_true",help="车端离线语音；看板开启监听后才采集麦克风，仅本机监听")
    parser.add_argument("--voice-model",default=str(ROOT.parent/"models/vosk-model-small-cn-0.22"))
    parser.add_argument("--voice-device",default="plughw:CARD=Camera,DEV=0",help="ALSA采集设备，默认使用相机麦克风")
    args = parser.parse_args()
    observer = None
    if args.vlm_agent:
        if not args.ros or args.host not in (None, "127.0.0.1"):
            parser.error("--vlm-agent 需要 --ros 且只允许本机监听。录像请用 python -m vlm.replay")
        args.host = "127.0.0.1"
        from vlm.observer import LocalObserver
        from vlm.core import settings
        observer = LocalObserver(settings())
    if args.ros and args.camera_preview:
        parser.error("实车模式使用ROS相机，不需要--camera-preview")
    if (args.camera_preview or args.voice) and args.host not in (None, "127.0.0.1"):
        parser.error("真实USB预览/车端语音仅支持--host 127.0.0.1；电脑访问请使用SSH转发")
    args.host = args.host or ("127.0.0.1" if args.camera_preview or args.voice else "0.0.0.0")
    from brain.configuration import load_config
    cfg = load_config(args.config)
    mode = "ros" if args.ros else "mock"
    snapshots = ROOT / "runtime" / mode / "snapshots"
    if args.ros:
        from brain.ros_robot import RosRobot
        robot = RosRobot(cfg, str(snapshots))
    else:
        from bridge.mock_robot import MockRobot
        robot = MockRobot(cfg, str(snapshots), args.speed)
    camera_preview = None
    voice_listener = None
    try:
        if args.camera_preview:
            from sensors.camera_preview import CameraPreview
            camera_preview = CameraPreview(args.camera_device or cfg["real"]["camera_device"])
        if args.voice:
            from voice.listener import VoiceListener
            voice_listener = VoiceListener(args.voice_model,args.voice_device)
        app, sio, runtime = create_runtime(cfg, robot, mode, camera_preview=camera_preview,
                                           voice_listener=voice_listener, visual_observer=observer)
    except Exception:
        if voice_listener:
            voice_listener.close()
        if camera_preview:
            camera_preview.close()
        if hasattr(robot,"close"):
            robot.close()
        raise
    thread = threading.Thread(target=runtime["pump"], daemon=True)
    thread.start()
    def terminate(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, terminate)
    try:
        sio.run(app, host=args.host, port=args.port, allow_unsafe_werkzeug=True)
    except KeyboardInterrupt:
        pass
    finally:
        runtime["stop"].set()
        if runtime["voice"]:
            runtime["voice"].disable()
        if voice_listener:
            voice_listener.close()
        robot.set_estop(True)
        if hasattr(robot, "close"):
            robot.close()
        thread.join(timeout=2)
        if camera_preview:
            camera_preview.close()


if __name__ == "__main__":
    main()
