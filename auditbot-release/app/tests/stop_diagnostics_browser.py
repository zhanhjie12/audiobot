"""Preview synthetic stop faults through the real bridge and page, never real ROS."""
import base64
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time
import urllib.request

import yaml

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from bridge.mock_robot import MockRobot
from bridge.web_bridge import create_runtime
from safety.diagnostics import issue


def main():
    cfg=yaml.safe_load((ROOT/'brain/config_exhibit.yaml').read_text())
    out=ROOT.parent/'verification'
    out.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='auditbot-diagnostic-preview-') as directory:
        robot=MockRobot(cfg,str(Path(directory)/'snaps'))
        robot.set_estop(True)
        status={}
        robot.stop_status=lambda:{'estop':robot.estopped(),'release_ready':False,'release_pending':False,**status}
        app,sio,runtime=create_runtime(cfg,robot,root=directory)
        threading.Thread(target=lambda:sio.run(app,host='127.0.0.1',port=5018,allow_unsafe_werkzeug=True),daemon=True).start()
        threading.Thread(target=runtime['pump'],daemon=True).start()
        log=open(out/'stop_diagnostics_geckodriver.log','w')
        driver=subprocess.Popen(['geckodriver','--host','127.0.0.1','--port','4448'],stdout=log,stderr=subprocess.STDOUT)
        prefix=None
        def api(path,data=None):
            req=urllib.request.Request('http://127.0.0.1:4448'+path,
                data=json.dumps(data).encode() if data is not None else None,headers={'Content-Type':'application/json'})
            return json.load(urllib.request.urlopen(req,timeout=55))['value']
        def wait(fn,seconds=20):
            deadline=time.monotonic()+seconds
            while time.monotonic()<deadline:
                try:
                    value=fn()
                    if value:return value
                except (OSError,ValueError):pass
                time.sleep(.1)
            raise AssertionError('browser condition timed out')
        try:
            wait(lambda:api('/status'))
            session=api('/session',{'capabilities':{'alwaysMatch':{'browserName':'firefox','moz:firefoxOptions':{'args':['-headless']}}}})
            prefix='/session/'+session['sessionId']
            api(prefix+'/window/rect',{'width':1600,'height':1000})
            api(prefix+'/url',{'url':'http://127.0.0.1:5018/?exhibit=1&view=simple'})
            def js(source):return api(prefix+'/execute/sync',{'script':source,'args':[]})
            wait(lambda:js("return document.getElementById('controlBadge').textContent==='已取得控制权'"))
            js("window.auditbotErrors=[];window.addEventListener('error',e=>window.auditbotErrors.push(e.message));return true;")
            first=issue('amcl_covariance','AMCL定位不确定性过大',
                'X方向方差 0.04155 m²，允许 0～0.04000 m²（估计标准差约20.4厘米）。不是实测位置偏差。',
                '保持急停，核对地图和雷达匹配，等待定位收敛。')
            first['monotonic_s']=time.monotonic()
            status.update(reason='amcl_covariance',first_stop_diagnostic=first,current_diagnostic=first)
            wait(lambda:js("return document.getElementById('firstStopCause').textContent.includes('0.04155')"))
            status['current_diagnostic']=issue('operator_stale','控制页面心跳过期',
                '接收间隔 2.400秒，上限 2.000秒','重新获取控制权后再解除急停。')
            status['reason']='operator_stale'
            wait(lambda:js("return document.getElementById('currentStopBlock').textContent.includes('2.400')"))
            # Heartbeat control replies and pushed stop snapshots must agree on layout.
            runtime['mission'].busy=True
            reply_stop=threading.Event()
            def busy_replies():
                while not reply_stop.wait(.13):
                    sio.emit('control',{**status,'operator':True,'busy':True,'release_ready':False,
                        'reason':'task_busy','message':'任务正在执行，请先停止任务'})
            threading.Thread(target=busy_replies,daemon=True).start()
            js("window.layoutSamples=[];window.layoutTimer=setInterval(()=>{const r=document.getElementById('workspace').getBoundingClientRect();window.layoutSamples.push({top:r.top+scrollY,header:document.querySelector('header').getBoundingClientRect().height,notice:document.getElementById('controlMessage').dataset.notice});},15);return true;")
            time.sleep(2)
            reply_stop.set()
            samples=js("clearInterval(window.layoutTimer);return window.layoutSamples;")
            shift=max(row['top'] for row in samples)-min(row['top'] for row in samples)
            print(json.dumps({'workspace_shift_px':shift,'notice_states':sorted(set(row['notice'] for row in samples))}),flush=True)
            assert shift<=1, f'workspace moves {shift}px during identical busy/stop conditions'
            runtime['mission'].busy=False
            result=js("return {visible:!document.getElementById('stopDiagnostics').hidden,first:document.getElementById('firstStopCause').textContent,current:document.getElementById('currentStopBlock').textContent,recovery:document.getElementById('stopRecovery').textContent,errors:window.auditbotErrors}")
            assert result['visible'] and '0.04155' in result['first'] and '0.04000' in result['first']
            assert '2.400' in result['current'] and '不会自动解除' in result['recovery']
            assert result['errors']==[]
            (out/'stop_diagnostics_browser.png').write_bytes(base64.b64decode(api(prefix+'/screenshot')))
            result.update(ok=True,mode='isolated mock',real_motion_commands_sent=0)
            (out/'stop_diagnostics_browser.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
            print(json.dumps(result,ensure_ascii=False))
        finally:
            runtime['stop'].set()
            if prefix:
                try:
                    req=urllib.request.Request('http://127.0.0.1:4448'+prefix,method='DELETE')
                    urllib.request.urlopen(req,timeout=5).close()
                except OSError:pass
            driver.terminate()
            try:driver.wait(timeout=8)
            except subprocess.TimeoutExpired:
                driver.kill()
                driver.wait()
            log.close()


if __name__=='__main__':
    main()
