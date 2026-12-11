"""ALSA microphone to Vosk, enabled explicitly by the dashboard operator."""
from __future__ import annotations
import json
from pathlib import Path
import selectors
import subprocess
import threading
import time
from voice.dialog import VoiceDialog


class VoiceListener:
    def __init__(self,model_path,device="default"):
        from vosk import Model,SetLogLevel
        if not Path(model_path).is_dir():
            raise ValueError("未找到中文离线语音模型，请检查--voice-model")
        SetLogLevel(-1)
        self.model=Model(str(model_path))
        self.device=device
        self.dialog=VoiceDialog()
        self.lock=threading.RLock()
        self.active=threading.Event()
        self.closed=threading.Event()
        self.callback=lambda event:None
        self.frames=0
        self.error=""
        self.session=0
        self.process=None
        self.thread=threading.Thread(target=self._run,daemon=True)
        self.thread.start()

    def bind(self,callback):
        self.callback=callback

    def _emit(self,events,session):
        for event in events:
            self.callback({**event,"session":session})

    def arm(self):
        with self.lock:
            self.session+=1
            events=self.dialog.arm(time.monotonic())
            self.error=""
            self.active.set()
            session=self.session
        self._emit(events,session)

    def disarm(self):
        with self.lock:
            self.session+=1
            self.active.clear()
            events=self.dialog.disarm()
            session=self.session
        self._emit(events,session)

    def reply(self,text,next_phase="wake"):
        with self.lock:
            events=self.dialog.reply(text,next_phase,time.monotonic())
            session=self.session
        self._emit(events,session)

    def reply_done(self,reply_id):
        with self.lock:
            events=self.dialog.reply_done(reply_id,time.monotonic())
            session=self.session
        self._emit(events,session)

    def health(self):
        with self.lock:
            return {"available":True,"enabled":self.dialog.enabled,"phase":self.dialog.phase,
                    "audio_chunks":self.frames,"error":self.error,"wake_word":self.dialog.wake_word,
                    "session":self.session}

    def _run(self):
        from vosk import KaldiRecognizer
        while not self.closed.is_set():
            if not self.active.wait(.1):
                continue
            proc=None
            with self.lock:session=self.session
            try:
                proc=subprocess.Popen(["arecord","-q","-D",self.device,"-t","raw","-f","S16_LE",
                    "-c","1","-r","16000"],stdout=subprocess.PIPE,stderr=subprocess.DEVNULL)
                self.process=proc
                decoder=KaldiRecognizer(self.model,16000)
                decoder.SetWords(True)
                with selectors.DefaultSelector() as selector:
                    selector.register(proc.stdout,selectors.EVENT_READ)
                    last_audio=time.monotonic()
                    while self.active.is_set() and not self.closed.is_set():
                        now=time.monotonic()
                        with self.lock:
                            if session!=self.session:
                                session=self.session
                                decoder.Reset()
                            events=self.dialog.tick(now)
                            decode=self.dialog.phase!="responding" and now>=self.dialog.ready_at
                        self._emit(events,session)
                        if not selector.select(.1):
                            if now-last_audio>2:
                                raise RuntimeError("麦克风没有新数据")
                            continue
                        data=proc.stdout.read1(3200)
                        if not data:
                            raise RuntimeError("麦克风采集退出或设备被占用")
                        last_audio=time.monotonic()
                        with self.lock:self.frames+=1
                        if not decode:
                            decoder.Reset()
                            continue
                        if decoder.AcceptWaveform(data):
                            result=json.loads(decoder.Result())
                            words=result.get("result",[])
                            confidence=sum(word.get("conf",0) for word in words)/len(words) if words else 0
                            with self.lock:
                                if session!=self.session or not self.active.is_set():
                                    decoder.Reset()
                                    continue
                                events=self.dialog.feed(result.get("text",""),time.monotonic(),confidence)
                            self._emit(events,session)
            except Exception as error:
                with self.lock:
                    current=session==self.session
                    if current:
                        self.error=str(error) if isinstance(error,RuntimeError) else type(error).__name__
                        self.active.clear()
                        self.dialog.disarm()
                if current:
                    self._emit([{"kind":"error","phase":"off","text":"语音采集停止："+self.error}],session)
            finally:
                if proc is not None:
                    proc.terminate()
                    try:proc.wait(timeout=1)
                    except subprocess.TimeoutExpired:proc.kill();proc.wait()
                    if proc.stdout:proc.stdout.close()
                self.process=None

    def close(self):
        self.active.clear()
        self.closed.set()
        self.thread.join(timeout=3)
