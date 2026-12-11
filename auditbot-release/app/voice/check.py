"""Bounded real microphone + real buzzer check; no planner or velocity publisher."""
from __future__ import annotations
import argparse
from pathlib import Path
import threading
import time


def main():
    parser=argparse.ArgumentParser(description="实车唤醒与短鸣测试：保持急停，任务只显示，不执行")
    parser.add_argument("--seconds",type=int,default=30)
    parser.add_argument("--model",default=str(Path(__file__).resolve().parents[2]/"models/vosk-model-small-cn-0.22"))
    parser.add_argument("--device",default="plughw:CARD=Camera,DEV=0")
    args=parser.parse_args()
    if not 1<=args.seconds<=300:
        parser.error("测试时长应为1–300秒")
    import json
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import Bool,String,UInt8
    from brain.ros_robot import RosRobot
    from voice.listener import VoiceListener

    class Probe(Node):
        # Reuse the same acknowledged buzzer request as the full robot adapter.
        beep=RosRobot.beep
        def __init__(self):
            super().__init__("auditbot_voice_check")
            self._motor={}
            self._received={}
            self.buzzer_pub=self.create_publisher(UInt8,"/buzzer/beep",1)
            self.stop_pub=self.create_publisher(Bool,"/emergency_stop",1)
            self.create_subscription(String,"/motor_status",self.receive,qos_profile_sensor_data)
        def receive(self,msg):
            try:data=json.loads(msg.data)
            except ValueError:return
            if isinstance(data,dict):
                self._motor=data
                self._received["motor"]=time.monotonic()

    rclpy.init()
    node=Probe()
    listener=None
    spin=None
    replies=[]
    stop_held=False
    try:
        deadline=time.monotonic()+5
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.1)
            if node._motor and node.count_subscribers("/buzzer/beep")>0:break
        if node.count_publishers("/cmd_vel") or node.count_publishers("/nav/cmd_vel"):
            raise RuntimeError("已有运动控制程序，请先关闭再进行独立语音测试")
        if node._motor.get("buzzer_api")!=1:
            raise RuntimeError("尚未收到新版蜂鸣器固件反馈")
        if node._motor.get("active",True):
            raise RuntimeError("底盘正在执行命令，拒绝开始测试")
        deadline=time.monotonic()+2
        stop_held=True
        while time.monotonic()<deadline:
            node.stop_pub.publish(Bool(data=True))
            rclpy.spin_once(node,timeout_sec=.1)
            if node._motor.get("estop") is True:break
        if node._motor.get("estop") is not True:
            raise RuntimeError("未收到锁存急停确认")
        node.create_timer(.2,lambda:node.stop_pub.publish(Bool(data=True)))
        def spin_loop():
            try:rclpy.spin(node)
            except ExternalShutdownException:pass
        spin=threading.Thread(target=spin_loop,daemon=True)
        spin.start()
        listener=VoiceListener(args.model,args.device)
        def response(reply_id,session):
            ok=node.beep(2)
            if listener.health()["session"]!=session:return
            if ok:listener.reply_done(reply_id)
            else:
                print("蜂鸣器未确认，已关闭监听；检查电量和连接",flush=True)
                listener.disarm()
        def event(data):
            if data["kind"]=="command":
                print("识别到任务（仅预览，不执行）："+data["text"],flush=True)
            elif data["kind"]=="reply":
                print("唤醒成功，正在短鸣，请等待…",flush=True)
            else:print(data.get("text",""),flush=True)
            if data["kind"]=="reply":
                thread=threading.Thread(target=response,args=(data["reply_id"],data["session"]),daemon=True)
                replies.append(thread);thread.start()
        listener.bind(event)
        print(f"开始{args.seconds}秒本地语音测试，车轮保持停止。请说“小车小车”，等两声短鸣和提示后再说任务。",flush=True)
        listener.arm()
        deadline=time.monotonic()+args.seconds
        while time.monotonic()<deadline and listener.health()["enabled"]:
            time.sleep(.1)
    except KeyboardInterrupt:
        pass
    finally:
        if listener:
            listener.disarm()
            listener.close()
        for thread in replies:thread.join(timeout=2)
        if stop_held:node.stop_pub.publish(Bool(data=True))
        rclpy.try_shutdown()
        if spin:spin.join(timeout=2)
        node.destroy_node()
    print("测试结束，麦克风已关闭；底盘急停保持锁存。",flush=True)


if __name__=="__main__":main()
