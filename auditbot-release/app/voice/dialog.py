"""Offline wake/command dialog. No robot access, recording files, or cloud audio."""
from __future__ import annotations
import re
import uuid
from brain.basic_commands import is_stop_instruction


def normalize_text(text):
    text=re.sub(r"\s+","",str(text)).strip("，。！？,.!?")
    return re.sub(r"[abc](?=区)",lambda match:match[0].upper(),text,flags=re.I)


class VoiceDialog:
    def __init__(self,wake_word="小车小车",command_timeout=10):
        self.wake_word=wake_word
        self.command_timeout=command_timeout
        self.enabled=False
        self.phase="off"
        self.deadline=0.0
        self.ready_at=0.0
        self.reply_id=None
        self.reply_next="wake"

    def arm(self,now):
        self.enabled=True
        self.phase="wake"
        self.ready_at=now+.3
        self.reply_id=None
        return [{"kind":"state","phase":"wake","text":"监听中，请说“小车小车”"}]

    def disarm(self):
        self.enabled=False
        self.phase="off"
        self.reply_id=None
        return [{"kind":"state","phase":"off","text":"车端语音已关闭"}]

    def reply(self,text,next_phase,now):
        if not self.enabled:
            return []
        self.phase="responding"
        self.reply_id=uuid.uuid4().hex
        self.reply_next=next_phase
        self.deadline=now+8
        return [{"kind":"reply","phase":"responding","text":text,"reply_id":self.reply_id}]

    def reply_done(self,reply_id,now):
        if not self.enabled or self.phase!="responding" or reply_id!=self.reply_id:
            return []
        self.phase=self.reply_next
        self.reply_id=None
        self.ready_at=now+.1
        self.deadline=now+self.command_timeout
        text="请说任务，例如：前进十厘米" if self.phase=="command" else "监听中，请说“小车小车”"
        return [{"kind":"state","phase":self.phase,"text":text}]

    def tick(self,now):
        if self.enabled and self.phase in ("responding","command") and now>self.deadline:
            self.phase="wake"
            self.reply_id=None
            self.ready_at=now+.3
            return [{"kind":"state","phase":"wake","text":"等待超时，请重新说“小车小车”"}]
        return []

    def feed(self,text,now,confidence=1.0):
        events=self.tick(now)
        text=normalize_text(text)
        if not self.enabled or self.phase=="responding" or now<self.ready_at or not text:
            return events
        if confidence<.65:
            if self.phase=="command":
                events+=self.reply("没听清，请再说一次任务","command",now)
            return events
        if is_stop_instruction(text):
            self.phase="wake"
            self.ready_at=now+1
            return events+[{"kind":"command","text":"停止","phase":"wake"}]
        if self.phase=="wake":
            if self.wake_word in text:
                return events+self.reply("我在，请说任务","command",now)
            return events
        if self.phase=="command":
            if len(text)>500 or self.wake_word in text:
                return events+self.reply("请单独说一条任务","command",now)
            self.phase="wake"
            self.ready_at=now+1
            return events+[{"kind":"command","text":text,"phase":"wake"}]
        return events
