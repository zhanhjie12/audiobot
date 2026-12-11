"""Bind offline voice to the existing operator lease and task submission path."""
import threading
import time


class VoiceControl:
    def __init__(self, listener, lease, robot, mode, submit, emit, allowed):
        self.listener, self.lease, self.robot, self.mode = listener, lease, robot, mode
        self.submit, self.emit, self.allowed = submit, emit, allowed
        self.lock = threading.RLock()
        self.owner = None
        self.generation = 0
        self.error = ""
        listener.bind(self.on_event)

    def health(self):
        health = self.listener.health()
        return {**health,"error":self.error or health.get("error",""),
                "response":"simulated_beep" if self.mode=="mock" else "buzzer"}

    def enable(self, sid):
        with self.lock:
            if not self.lease.owns(sid,time.monotonic()) or not self.allowed():
                return {"ok":False,"reason":"no_control_or_busy"}
            if self.owner is not None:
                return {"ok":False,"reason":"already_enabled"}
            self.owner = sid
            self.generation += 1
            self.error = ""
            self.listener.arm()
            return {"ok":True}

    def disable(self):
        with self.lock:
            self.owner = None
            self.generation += 1
            self.listener.disarm()

    def on_event(self, event):
        with self.lock:
            if event.get("session") != self.listener.health().get("session"):
                return
            if event["kind"]=="state" and event["phase"]=="off":
                self.emit("voice",{**event,**self.health()})
                return
            if self.owner is None:
                return
            if not self.lease.owns(self.owner,time.monotonic()):
                self.disable()
                return
            if event["kind"]=="error":
                self.emit("voice",{**event,**self.health()})
                self.disable()
                return
            self.emit("voice",{**event,**self.health()})
            if event["kind"]=="reply":
                generation = self.generation
                threading.Thread(target=self._respond,args=(event["reply_id"],generation),daemon=True).start()
            elif event["kind"]=="command":
                result = self.submit(self.owner,event["text"])
                self.emit("voice_result",{"text":event["text"],**result})

    def _respond(self, reply_id, generation):
        # Mock mode deliberately never touches ROS or physical GPIO.
        try:
            ok = self.mode=="mock" or (hasattr(self.robot,"beep") and self.robot.beep(2))
        except Exception:
            ok = False
        time.sleep(.4 if self.mode=="mock" else .05)
        with self.lock:
            if generation!=self.generation or self.owner is None:
                return
            if not self.lease.owns(self.owner,time.monotonic()):
                self.disable()
                return
            if not ok:
                self.error = "蜂鸣器未确认：检查固件接口、电量与底盘连接；语音已关闭"
                self.emit("voice",{"kind":"error","text":self.error})
                self.disable()
                return
            self.listener.reply_done(reply_id)
