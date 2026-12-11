"""Local-only USB preview; no ROS, motor commands or model calls."""
import argparse
import threading
import time
import cv2
from flask import Flask, Response, jsonify

DEVICE = '/dev/v4l/by-id/usb-2MP_USB_Camera_2MP_USB_Camera_04434000_P120800_SN0002-video-index0'
PAGE = '''<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>真实相机预览</title>
<style>body{max-width:960px;margin:auto;padding:24px;background:#0a1222;color:#eef3fb;font:16px system-ui}p{line-height:1.7}img{width:100%;aspect-ratio:4/3;object-fit:contain;background:#141f35;border-radius:12px}</style>
<h1>真实USB相机预览</h1><p>独立预览，不发送底盘指令。孪生感知仍使用模拟数据。</p>
<img id="camera" alt="等待图像"><p id="status">等待图像…</p>
<p>在启动终端按Ctrl+C关闭。启动实车相机节点前请先关闭本服务。</p>
<script>const img=document.getElementById('camera'),status=document.getElementById('status');let pending=false;
img.onload=()=>{pending=false;status.textContent='真实相机 · 更新于 '+new Date().toLocaleTimeString()};
img.onerror=()=>{pending=false;status.textContent='暂无新鲜画面，请检查连接或启动终端'};
setInterval(()=>{if(!pending){pending=true;img.src='/frame.jpg?t='+Date.now()}},200);</script></html>'''

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--device',default=DEVICE)
    parser.add_argument('--port',type=int,default=5001)
    args=parser.parse_args()
    cap=cv2.VideoCapture(args.device,cv2.CAP_V4L2)
    if not cap.isOpened():
        cap.release()
        parser.error('无法打开相机；检查USB连接并关闭占用相机的其他程序')
    cap.set(cv2.CAP_PROP_FRAME_WIDTH,640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT,480)
    cap.set(cv2.CAP_PROP_BUFFERSIZE,1)
    state={'jpeg':None,'stamp':0.0,'frames':0}
    lock=threading.Lock()
    stopped=threading.Event()
    def capture():
        while not stopped.is_set():
            ok,frame=cap.read()
            if ok and frame is not None:
                encoded,jpg=cv2.imencode('.jpg',frame,[cv2.IMWRITE_JPEG_QUALITY,75])
                if encoded:
                    with lock:
                        state.update(jpeg=jpg.tobytes(),stamp=time.monotonic(),frames=state['frames']+1)
            stopped.wait(.2)
    worker=threading.Thread(target=capture,daemon=True)
    worker.start()
    app=Flask(__name__)
    @app.get('/')
    def page():
        return Response(PAGE,content_type='text/html; charset=utf-8')
    @app.get('/frame.jpg')
    def image():
        with lock:
            jpeg,stamp=state['jpeg'],state['stamp']
        if not jpeg or time.monotonic()-stamp>1.5:
            return Response('暂无新鲜图像',status=503,content_type='text/plain; charset=utf-8')
        return Response(jpeg,content_type='image/jpeg',headers={'Cache-Control':'no-store'})
    @app.get('/health')
    def health():
        with lock:
            age=time.monotonic()-state['stamp'] if state['stamp'] else None
            frames=state['frames']
        return jsonify(source='usb_camera',connected=age is not None and age<=1.5,
                       frames=frames,frame_age_s=round(age,3) if age is not None else None)
    try:
        app.run(host='127.0.0.1',port=args.port,threaded=True,use_reloader=False)
    finally:
        stopped.set()
        worker.join(timeout=2)
        cap.release()

if __name__=='__main__':
    main()
