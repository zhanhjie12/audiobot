"""Optional real Firefox check. Local mock backend only; requires geckodriver."""
import base64
import argparse
import json
from pathlib import Path
import subprocess
import sys
import time
import urllib.error
import urllib.request

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--camera-preview", action="store_true", help="验证真实USB在孪生看板中的显示；只监听127.0.0.1")
    parser.add_argument("--voice",action="store_true",help="验证真实麦克风开关；只驱动MockRobot")
    args = parser.parse_args()
    suffix = "_usb" if args.camera_preview else ""
    if args.voice:suffix+="_voice"
    out = ROOT.parent / "verification"
    out.mkdir(exist_ok=True)
    logs = [open(out / "browser_backend.log", "w"), open(out / "geckodriver.log", "w")]
    server = subprocess.Popen([sys.executable, "-m", "bridge.web_bridge", "--mock", "--host", "127.0.0.1",
        "--port", "5014", "--speed", "50"] + (["--camera-preview"] if args.camera_preview else []) + (["--voice"] if args.voice else []), cwd=ROOT, stdout=logs[0], stderr=subprocess.STDOUT)
    driver = subprocess.Popen(["geckodriver", "--host", "127.0.0.1", "--port", "4445"], stdout=logs[1], stderr=subprocess.STDOUT)
    sid = None

    def api(path, data=None):
        req = urllib.request.Request("http://127.0.0.1:4445" + path,
            data=json.dumps(data).encode() if data is not None else None, headers={"Content-Type": "application/json"})
        try:
            return json.load(urllib.request.urlopen(req, timeout=30))["value"]
        except urllib.error.HTTPError as error:
            raise RuntimeError(error.read().decode()) from error

    def wait_for(check, seconds=10):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            result = check()
            if result:
                return result
            time.sleep(.1)
        raise AssertionError("browser condition not met")

    try:
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            try:
                api("/status")
                urllib.request.urlopen("http://127.0.0.1:5014/health", timeout=.5)
                break
            except Exception:
                time.sleep(.1)
        else:
            raise RuntimeError("backend/driver startup timeout")
        session = api("/session", {"capabilities": {"alwaysMatch": {"browserName": "firefox",
            "moz:firefoxOptions": {"args": ["-headless"]}}}})
        sid = session["sessionId"]
        prefix = "/session/" + sid
        api(prefix + "/window/rect", {"width": 1600, "height": 1000})
        api(prefix + "/url", {"url": "http://127.0.0.1:5014/?exhibit=1&view=full"})
        def js(script):
            return api(prefix + "/execute/sync", {"script": script, "args": []})
        def drag(selector, dx, dy):
            element = api(prefix + "/element", {"using":"css selector", "value":selector})
            js(f"document.querySelector({json.dumps(selector)}).scrollIntoView({{block:'center'}});return true;")
            api(prefix + "/actions", {"actions":[{"type":"pointer", "id":"mouse",
                "parameters":{"pointerType":"mouse"}, "actions":[
                {"type":"pointerMove", "duration":0, "origin":element, "x":0, "y":0},
                {"type":"pointerDown", "button":0},
                {"type":"pointerMove", "duration":250, "origin":"pointer", "x":dx, "y":dy},
                {"type":"pointerUp", "button":0}]}]})
        def bounds():
            return js("return Object.fromEntries([...document.querySelectorAll('.panel')].map(p=>{const r=p.getBoundingClientRect();return [p.id,{x:r.x,y:r.y,width:r.width,height:r.height}]}))")
        wait_for(lambda: js("return document.getElementById('modeBand').textContent==='数字孪生模式' && document.getElementById('tl').children.length>0"))
        if args.voice:
            def voice_health():
                return json.load(urllib.request.urlopen("http://127.0.0.1:5014/health"))["voice"]
            assert not voice_health()["enabled"]
            wait_for(lambda:js("return !document.getElementById('voiceToggle').disabled"))
            js("document.getElementById('voiceToggle').click();return true;")
            wait_for(lambda:voice_health()["enabled"] and voice_health()["audio_chunks"]>2)
            assert "关闭" in js("return document.getElementById('voiceToggle').textContent")
            js("document.getElementById('voiceToggle').click();return true;")
            wait_for(lambda:not voice_health()["enabled"])
            assert "实车蜂鸣器不响" in js("return document.getElementById('voiceReply').textContent")
        if args.camera_preview:
            wait_for(lambda: js("const i=document.getElementById('camImg');return getComputedStyle(i).display!=='none'&&i.complete&&i.naturalWidth===640&&i.naturalHeight===480"))
            assert "真实USB" in js("return document.getElementById('camTag').textContent")
            assert "模拟数据" in js("return document.getElementById('cameraContext').textContent")
            # Compare frames without returning private image content to tool output.
            js("window.firstPreviewSrc=document.getElementById('camImg').src;return true;")
            wait_for(lambda: js("return document.getElementById('camImg').src!==window.firstPreviewSrc"))
        js("window.auditbotErrors=[];window.addEventListener('error',e=>window.auditbotErrors.push(e.message));return true;")
        initial = bounds()
        assert js("const p=document.querySelector('#instrPanel .panel-body').getBoundingClientRect(),b=document.getElementById('runBtn').getBoundingClientRect();return b.top>=p.top&&b.bottom<=p.bottom")
        assert js("return document.getElementById('instr').tagName==='TEXTAREA'")
        assert js("return document.querySelectorAll('.panel-resize').length") == 8
        # Real pointer input: independently resize all eight panels, including columns.
        drag("#instrPanel .panel-resize", 60, 90)
        resized = bounds()
        assert abs(resized["instrPanel"]["height"] - initial["instrPanel"]["height"] - 90) < 2
        assert abs(resized["instrPanel"]["width"] - initial["instrPanel"]["width"] - 60) < 2
        for name in initial:
            if name != "instrPanel":
                drag(f"#{name} .panel-resize", 0, 40)
        right_before = bounds()["camPanel"]["width"]
        drag("#camPanel .panel-resize", -40, 0)
        assert abs(bounds()["camPanel"]["width"] - right_before - 40) < 2
        resized = bounds()
        for name in initial:
            expected = 90 if name == "instrPanel" else 40
            assert abs(resized[name]["height"] - initial[name]["height"] - expected) < 2, name
        rectangles = list(resized.values())
        for i, a in enumerate(rectangles):
            for b in rectangles[i+1:]:
                overlap_x = min(a["x"]+a["width"],b["x"]+b["width"]) - max(a["x"],b["x"])
                overlap_y = min(a["y"]+a["height"],b["y"]+b["height"]) - max(a["y"],b["y"])
                assert overlap_x <= 1 or overlap_y <= 1, "panels overlap"
        assert not js("return window.auditbotErrors")
        api(prefix + "/refresh", {})
        wait_for(lambda: js("return document.getElementById('modeBand').textContent==='数字孪生模式'"))
        restored = bounds()
        for name in resized:
            assert abs(restored[name]["height"] - resized[name]["height"]) < 2, name
            assert abs(restored[name]["width"] - resized[name]["width"]) < 2, name
        js("window.auditbotErrors=[];window.addEventListener('error',e=>window.auditbotErrors.push(e.message));document.getElementById('resetLayout').click();return true;")
        reset = bounds()
        assert all(abs(reset[name]["height"]-initial[name]["height"])<2 for name in initial)
        assert js("return localStorage.getItem('auditbot.dashboard.layout.v1')") is None
        # Narrow screens stack modules and permit vertical resizing without overflow.
        api(prefix + "/window/rect", {"width":390, "height":844})
        wait_for(lambda: js("return document.documentElement.clientWidth<560"))
        assert js("return document.documentElement.scrollWidth<=document.documentElement.clientWidth+1")
        mobile_before = bounds()["instrPanel"]["height"]
        drag("#instrPanel .panel-resize", 0, 50)
        assert abs(bounds()["instrPanel"]["height"]-mobile_before-50)<2
        (out / ("dashboard_mobile_resizable"+suffix+".png")).write_bytes(base64.b64decode(api(prefix + "/screenshot")))
        js("document.getElementById('resetLayout').click();return true;")
        api(prefix + "/window/rect", {"width":1600, "height":1000})
        wait_for(lambda: js("return document.documentElement.clientWidth>1100"))
        # Selecting a shortcut only edits the prompt; plain Enter adds a newline.
        count = js("return document.querySelectorAll('#tl .ev').length")
        js("document.querySelector('.chips button').click();return true;")
        time.sleep(.3)
        assert js("return document.querySelectorAll('#tl .ev').length") == count
        assert "只导航" in js("return document.getElementById('instr').value")
        api(prefix + "/actions", {"actions":[{"type":"key", "id":"keyboard", "actions":[
            {"type":"keyDown", "value":"\ue006"},{"type":"keyUp", "value":"\ue006"}]}]})
        assert "\n" in js("return document.getElementById('instr').value")
        assert js("return document.querySelectorAll('#tl .ev').length") == count
        js("document.querySelector('[data-attack=offline]').click();return true;")
        wait_for(lambda: js("return document.getElementById('onlineText').textContent.includes('离线')"))
        # A refresh stops the mock car through the operator-disconnect contract.
        wait_for(lambda:js("return document.getElementById('claimControl').hidden"))
        js("if(document.getElementById('estop').classList.contains('armed'))document.getElementById('releaseStop').click();return true;")
        wait_for(lambda: js("return !document.getElementById('estop').classList.contains('armed')"))
        js("document.getElementById('instr').value='到A区然后返回起点';document.getElementById('instr').focus();return true;")
        api(prefix + "/actions", {"actions":[{"type":"key", "id":"keyboard", "actions":[
            {"type":"keyDown", "value":"\ue009"},{"type":"keyDown", "value":"\ue006"},
            {"type":"keyUp", "value":"\ue006"},{"type":"keyUp", "value":"\ue009"}]}]})
        wait_for(lambda: js("return document.getElementById('tl').textContent.includes('任务完成')"))
        assert js("return document.getElementById('activePrompt').textContent") == "到A区然后返回起点"
        def completions():
            return js("return [...document.querySelectorAll('#tl .msg')].filter(e=>e.textContent.includes('任务完成')).length")
        for text,skill in (("前进10厘米","move_forward"),("左转30度","turn"),("右转30度","turn")):
            completed=completions()
            wait_for(lambda:js("return !document.getElementById('runBtn').disabled"))
            js(f"document.getElementById('instr').value={json.dumps(text)};document.getElementById('runBtn').click();return true;")
            wait_for(lambda:completions()>completed)
            assert skill in js("return document.getElementById('planBox').textContent")
            assert js("return document.getElementById('activePrompt').textContent")==text
        js("document.getElementById('instr').value='左转90度';document.getElementById('runBtn').click();return true;")
        wait_for(lambda:json.load(urllib.request.urlopen("http://127.0.0.1:5014/health"))["busy"])
        js("document.getElementById('stopBtn').click();return true;")
        wait_for(lambda:js("return document.getElementById('estop').classList.contains('armed')&&document.getElementById('tl').textContent.includes('停止请求')"))
        wait_for(lambda:not json.load(urllib.request.urlopen("http://127.0.0.1:5014/health"))["busy"])
        js("document.getElementById('releaseStop').click();return true;")
        wait_for(lambda:js("return !document.getElementById('estop').classList.contains('armed')"))
        errors = js("return window.auditbotErrors")
        assert not errors, errors
        wait_for(lambda: js("return !document.getElementById('mapPanel').classList.contains('offline') && !document.getElementById('camPanel').classList.contains('offline')"))
        js("window.scrollTo(0,0);return true;")
        (out / ("dashboard_browser_verified"+suffix+".png")).write_bytes(base64.b64decode(api(prefix + "/screenshot")))
        js("document.querySelector('[data-attack=netdrop]').click();return true;")
        began = time.monotonic()
        wait_for(lambda: js("return document.getElementById('mapPanel').classList.contains('offline') && document.getElementById('camPanel').classList.contains('offline')"), seconds=2.5)
        freeze_s = time.monotonic() - began
        assert freeze_s < 2.2, freeze_s
        # Changing a frozen canvas size must preserve the last image instead of clearing it.
        before_map = bounds()["mapPanel"]["height"]
        drag("#mapPanel .panel-resize", 0, 40)
        assert abs(bounds()["mapPanel"]["height"] - before_map - 40) < 2
        assert js("return document.getElementById('mapPanel').classList.contains('offline')")
        assert js("const c=document.getElementById('map'),p=c.getContext('2d').getImageData(0,0,c.width,c.height).data;for(let i=3;i<p.length;i+=4)if(p[i])return true;return false;")
        # UI-only survey coordinates: negative values and A->B->C->D ordering.
        # The backend remains MockRobot and receives no new motion instruction.
        survey={'size':2,'fence':[[-.148,1.75],[-.164,-.236],[1.822,-.225],[1.816,1.747]],
                'start':{'x':0,'y':0},'start_yaw':0,'zones':{}}
        wait_for(lambda:js("return !document.getElementById('mapPanel').classList.contains('offline')"))
        survey_ok=js("applyArena("+json.dumps(survey)+");"
            "const canvas=document.getElementById('map'),ctx=canvas.getContext('2d'),points=[],move=ctx.moveTo,line=ctx.lineTo;"
            "ctx.moveTo=function(x,y){if(this.getLineDash().length)points.push([x,y]);return move.call(this,x,y)};"
            "ctx.lineTo=function(x,y){if(this.getLineDash().length)points.push([x,y]);return line.call(this,x,y)};"
            "try{drawMap()}finally{ctx.moveTo=move;ctx.lineTo=line}"
            "return points.length===4&&points.every(([x,y])=>x>0&&x<canvas.width&&y>0&&y<canvas.height)&&"
            "Math.max(...points.map(p=>p[0]))-Math.min(...points.map(p=>p[0]))>canvas.width*.2;")
        assert survey_ok
        js("window.scrollTo(0,0);return true;")
        (out / "dashboard_survey_boundary.png").write_bytes(base64.b64decode(api(prefix + "/screenshot")))
        # Losing the heartbeat requires an explicit claim, then a separate unlock.
        wait_for(lambda:js("return !document.getElementById('claimControl').hidden"))
        assert js("return document.getElementById('releaseStop').disabled")
        js("document.getElementById('claimControl').click();return true;")
        wait_for(lambda:js("return document.getElementById('claimControl').hidden&&!document.getElementById('releaseStop').disabled"))
        assert js("return document.getElementById('estop').classList.contains('armed')")
        js("document.getElementById('releaseStop').click();return true;")
        wait_for(lambda:js("return document.getElementById('stopIndicator').textContent==='急停已解除'"))
        js("document.getElementById('estop').click();return true;")
        wait_for(lambda:js("return document.getElementById('stopIndicator').textContent==='急停已锁存'"))
        js("document.getElementById('estop').click();return true;")
        time.sleep(.2)
        assert js("return document.getElementById('estop').classList.contains('armed')")
        # Demonstration layout: four modules, compact camera and separate saved sizes.
        js("document.getElementById('viewToggle').click();window.scrollTo(0,0);return true;")
        assert js("return document.body.classList.contains('simple')")
        visible=js("return [...document.querySelectorAll('.panel')].filter(p=>p.getClientRects().length).map(p=>p.id).sort()")
        assert visible==sorted(['instrPanel','camPanel','mapPanel','timelinePanel'])
        assert bounds()['camPanel']['width']<bounds()['mapPanel']['width']
        assert bounds()['camPanel']['height']==360
        assert js("return document.querySelector('header').contains(document.querySelector('.control-bar'))")
        simple_height=bounds()['camPanel']['height']
        drag('#camPanel .panel-resize',0,40)
        assert abs(bounds()['camPanel']['height']-simple_height-40)<2
        api(prefix + '/refresh',{})
        wait_for(lambda:js("return document.getElementById('modeBand').textContent==='数字孪生模式'"))
        assert js("return document.body.classList.contains('simple')")
        assert abs(bounds()['camPanel']['height']-simple_height-40)<2
        wait_for(lambda:js("return !document.getElementById('mapPanel').classList.contains('offline')&&!document.getElementById('camPanel').classList.contains('offline')"))
        js("window.scrollTo(0,0);window.auditbotErrors=[];window.addEventListener('error',e=>window.auditbotErrors.push(e.message));return true;")
        (out/'dashboard_simple_verified.png').write_bytes(base64.b64decode(api(prefix+'/screenshot')))
        api(prefix + '/window/rect',{'width':390,'height':844})
        wait_for(lambda:js("return document.documentElement.clientWidth<560"))
        assert js("return document.documentElement.scrollWidth<=document.documentElement.clientWidth+1")
        api(prefix + '/window/rect',{'width':1600,'height':1000})
        assert not js("return window.auditbotErrors")
        health = json.load(urllib.request.urlopen("http://127.0.0.1:5014/health"))
        assert health["estop"]
        result = {"connected": True, "completed_fixed_point_mission": True, "javascript_errors": errors,
                  "real_usb_preview":args.camera_preview,
                  "voice_armed_and_closed":args.voice,
                  "survey_polygon_with_negative_coordinates":survey_ok,
                  "expired_control_explicit_reclaim":True,"separate_confirmed_unlock":True,
                  "emergency_stop_never_unlocks":True,"simple_view_modules":4,"simple_layout_persisted":True,
                  "camera_source":health["camera"]["source"], "robot_mode":health["mode"],
                  "resizable_panels":8, "layout_persisted":True, "reset_layout":True,
                  "panels_overlap":False, "mobile_resize":True, "mobile_horizontal_overflow":False,
                  "multiline_prompt":True, "shortcut_requires_run":True, "ctrl_enter_submits":True,
                  "submitted_prompt_visible":True,
                  "basic_forward_and_signed_turns":True,"stop_interrupts_busy_task":True,
                  "run_button_visible":True, "right_column_resize":True, "frozen_map_resize_preserved":True,
                  "netdrop_panels_frozen_s": freeze_s, "netdrop_estop": health["estop"]}
        (out / ("browser_result"+suffix+".json")).write_text(json.dumps(result, ensure_ascii=False, indent=2))
        print(json.dumps(result, ensure_ascii=False))
    except Exception:
        if sid:
            try:
                details=js("return {errors:window.auditbotErrors,control:document.getElementById('controlMessage').textContent,badge:document.getElementById('controlBadge').textContent,stop:document.getElementById('stopIndicator').textContent,runDisabled:document.getElementById('runBtn').disabled,claimHidden:document.getElementById('claimControl').hidden}")
                details['health']=json.load(urllib.request.urlopen('http://127.0.0.1:5014/health',timeout=2))
                (out/'browser_failure.json').write_text(json.dumps(details,ensure_ascii=False,indent=2))
                (out/'browser_failure.png').write_bytes(base64.b64decode(api(prefix+'/screenshot')))
                print(json.dumps(details,ensure_ascii=False),flush=True)
            except Exception:
                pass
        raise
    finally:
        if sid:
            try:
                urllib.request.urlopen(urllib.request.Request("http://127.0.0.1:4445/session/" + sid, method="DELETE"), timeout=5)
            except Exception:
                pass
        for proc in (driver, server):
            proc.terminate()
            try:
                proc.wait(timeout=4)
            except subprocess.TimeoutExpired:
                proc.kill(); proc.wait()
        for log in logs:
            log.close()


if __name__ == "__main__":
    main()
