/* 实车与模拟连接使用相同消息协议，但后端控制器完全隔离。
 * 本页只维护短时运动意图；实际停车仍依赖树莓派和固件看门狗。 */
(() => {
  const get=id=>document.getElementById(id);
  const buttons=[...document.querySelectorAll('[data-drive]')];
  const modes=[...document.querySelectorAll('[name="control-mode"]')];
  let socket=null,state=null,challenge=null,seq=0,held=null,holdTimer,heartbeat,authTimer;
  let lastState=0,pingId=0,scale=60,pose=null,lastError='',intentional=false,diagnostic=null;
  const pings=new Map(),trail=[];
  const demo=()=>document.querySelector('[name="control-mode"]:checked').value==='demo';
  function info(text,error=false){get('robot-result').textContent=text;get('robot-result').classList.toggle('error',error);}
  function log(text){const item=document.createElement('li');item.textContent=`${new Date().toLocaleTimeString()}  ${text}`;get('robot-events').prepend(item);while(get('robot-events').children.length>30)get('robot-events').lastChild.remove();}
  function send(type,fields={}){if(socket?.readyState!==WebSocket.OPEN)return false;socket.send(JSON.stringify({type,seq:++seq,challenge,...fields}));return true;}
  function stop(notify=false){held=null;clearInterval(holdTimer);buttons.forEach(b=>b.classList.remove('held'));const sent=send('stop');if(notify){info(sent?'停车指令已发送，等待底盘回执。':'未连接，无可发送的控制指令。');}}
  function online(){return Boolean(state)&&socket?.readyState===WebSocket.OPEN&&performance.now()-lastState<700;}
  function controls(){
    const live=online(),allowed=live&&state.ready&&state.owner==='self',connecting=socket&&socket.readyState<2;
    const reason=!live?'请先连接':state.owner!=='self'?'请先取得控制权':state.reason||'按住发送，松开停车';
    buttons.forEach(b=>{b.disabled=!allowed;b.title=reason;});
    get('robot-claim').disabled=!live||state.owner!==null;
    get('robot-release').disabled=!live||state.owner!=='self';
    get('robot-reset').disabled=!live||state.owner!=='self'||!state.estop;
    get('robot-stop').disabled=!live;get('robot-estop').disabled=!live||Boolean(state?.estop);
    get('robot-connect-button').disabled=Boolean(connecting);
    get('robot-disconnect').disabled=!connecting;
    modes.forEach(radio=>radio.disabled=Boolean(connecting));
    if(!allowed&&held)stop();
  }
  function transmit(){if(!held||!online()){stop();return;}const vx=held[0]?Math.sign(held[0])*Number(get('drive-speed').value):0;send('drive',{vx,wz:held[1]});}
  function begin(button){if(button.disabled||held)return;held=button.dataset.drive.split(',').map(Number);button.classList.add('held');transmit();holdTimer=setInterval(transmit,100);}
  buttons.forEach(button=>{
    button.addEventListener('pointerdown',event=>{if(event.button!==0||button.disabled)return;event.preventDefault();button.setPointerCapture(event.pointerId);begin(button);});
    for(const name of ['pointerup','pointercancel','lostpointercapture'])button.addEventListener(name,()=>{if(held)stop();});
    button.addEventListener('contextmenu',event=>event.preventDefault());
    button.addEventListener('keydown',event=>{if(!event.repeat&&['Space','Enter'].includes(event.code)){event.preventDefault();begin(button);}});
    button.addEventListener('keyup',event=>{if(['Space','Enter'].includes(event.code)){event.preventDefault();stop(true);}});
    button.addEventListener('blur',()=>{if(held)stop();});
  });
  window.addEventListener('blur',()=>{if(held)stop();});
  document.addEventListener('visibilitychange',()=>{if(document.hidden)stop();});
  window.addEventListener('pagehide',()=>{stop();socket?.close();});
  get('drive-speed').oninput=()=>{get('drive-speed-label').textContent=`${Number(get('drive-speed').value).toFixed(2)} m/s`;};
  get('robot-stop').onclick=()=>stop(true);
  get('robot-estop').onclick=()=>{stop();send('estop');};
  get('robot-reset').onclick=()=>{stop();send('reset');};
  get('robot-claim').onclick=()=>send('claim');
  get('robot-release').onclick=()=>{stop();send('release');};
  get('robot-disconnect').onclick=()=>{intentional=true;stop();send('release');socket?.close();};
  function modeChanged(){
    document.body.dataset.simulation=String(demo());
    get('robot-token').required=!demo();get('robot-token').disabled=demo();
    get('robot-connect-button').textContent=demo()?'启动模拟':'连接小车';
    get('robot-mode-note').textContent=demo()?'模拟数据 · 不连接实车':'实车模式';
    info(demo()?'启动模拟后点击接管。':diagnostic?.reason||'输入令牌并连接。');
    pose=null;trail.length=0;draw();controls();
  }
  modes.forEach(radio=>radio.onchange=modeChanged);
  async function diagnose(show=true){
    const button=get('robot-diagnose');button.disabled=true;button.textContent='检查中…';
    try{
      const response=await fetch('/connection-info',{signal:AbortSignal.timeout(6000)});
      if(!response.ok)throw new Error(`诊断接口 HTTP ${response.status}，请重启最新服务`);
      diagnostic=await response.json();
      const report=[`✓ Web 服务可达：${location.origin}`,`运行模式：${diagnostic.mode==='serial'?'实车串口':'未启用实车串口'}`,`控制令牌：${diagnostic.token_configured?'已设置':'未设置（实车连接需要 ROBOT_CONTROL_TOKEN）'}`,`串口：${diagnostic.serial_connected?'已连接':'未连接'}`,`底盘：${diagnostic.reason||'已通过检查'}`,'模拟联调：可用，可切换模式体验完整控制链路。'];
      get('robot-diagnostics').textContent=report.join('\n');
      if(show){get('robot-diagnostics').hidden=false;log('连接自检完成');}
      if(!online()&&!demo())info(diagnostic.reason||'服务可用，请输入控制令牌。',Boolean(diagnostic.reason));
    }catch(e){get('robot-diagnostics').textContent=`检查失败：${e.message}。确认 python run.py 已启动。`;get('robot-diagnostics').hidden=false;info('服务无法访问，请检查启动终端。',true);}
    finally{button.disabled=false;button.textContent='连接自检 ↗';}
  }
  get('robot-diagnose').onclick=()=>diagnose();
  function disconnected(){
    window.agentSession=null;window.agentVehicleMode=null;window.agentVehicleTask=null;window.dispatchEvent(new Event('robot-agent-state'));
    delete window.robotControlToken;held=null;clearInterval(holdTimer);clearInterval(heartbeat);clearTimeout(authTimer);
    state=null;lastState=0;pings.clear();buttons.forEach(b=>b.classList.remove('held'));controls();
    get('robot-link').textContent='未连接';
    for(const id of ['robot-speed','robot-battery','robot-motion','robot-rtt','robot-serial-rtt','robot-age'])get(id).textContent='未知';
    get('robot-pose').textContent='已断开 · 历史轨迹';get('robot-ack').textContent='底盘回执状态未知';
    info(lastError|| (intentional?'已断开':'连接中断，请重连。'),!intentional||Boolean(lastError));
    log(lastError||'连接关闭');
  }
  get('robot-connect').onsubmit=async event=>{
    event.preventDefault();if(socket&&socket.readyState<2)return;
    if(!demo()&&diagnostic&&(diagnostic.mode!=='serial'||!diagnostic.token_configured)){
      info('实车服务尚未配置。请设置 ROBOT_DIRECT_MODE=serial 和至少 16 位 ROBOT_CONTROL_TOKEN 后重启；无实车可切换模拟联调。',true);
      get('robot-diagnostics').hidden=false;return;
    }
    const token=get('robot-token').value,isDemo=demo();lastError='';intentional=false;seq=0;state=null;pose=null;trail.length=0;draw();
    socket=new WebSocket(`${location.protocol==='https:'?'wss':'ws'}://${location.host}${isDemo?'/ws/demo':'/ws/direct'}`);
    controls();get('robot-link').textContent='连接中';info('正在建立连接…');
    authTimer=setTimeout(()=>{lastError='连接认证超时，请检查服务与网络。';socket?.close();},6000);
    socket.onopen=()=>{socket.send(JSON.stringify({token:isDemo?'':token}));heartbeat=setInterval(()=>{
      if(pings.size>10)pings.clear();const id=++pingId;pings.set(id,performance.now());send('ping',{id});controls();
      if(lastState&&performance.now()-lastState>700){lastError='遥测推送中断，已停止发送运动指令。';stop();socket.close();}
    },250);};
    socket.onmessage=event=>{
      let data;try{data=JSON.parse(event.data);}catch{return;}
      if(data.type==='pong'){const started=pings.get(data.id);if(started!==undefined)get('robot-rtt').textContent=`${Math.round(performance.now()-started)} ms`;pings.delete(data.id);return;}
      if(data.type==='error'){held=null;clearInterval(holdTimer);lastError=data.detail;info(lastError,true);log(lastError);return;}
      if(data.type==='accepted'){
        if(data.command!=='drive'){const names={claim:'已取得控制权',release:'已释放控制权',stop:'已接收停车指令',estop:'软件急停已锁定',reset:'软件急停已复位，等待新指令'};log(names[data.command]||data.detail);}
        return;
      }
      if(data.type!=='state')return;
      window.agentSession=data.agent_session||null;window.agentVehicleMode=isDemo?'simulation':'real';
      window.agentVehicleTask=data.agent_task||null;window.dispatchEvent(new Event('robot-agent-state'));
      if(!state){
        clearTimeout(authTimer);log(isDemo?'模拟器已连接 / 不连接真实小车':'控制服务认证成功');
        if(!isDemo){window.robotControlToken=token;get('robot-token').value='';window.dispatchEvent(new Event('robot-authenticated'));}
      }
      state=data;challenge=data.challenge;lastState=performance.now();controls();
      get('robot-link').textContent=isDemo?'SIMULATION / 模拟数据':data.serial_connected?'实车串口已连接':'服务已连接 / 串口未就绪';
      info(data.reason|| (data.agent_task?.status==='running'?'Agent 正在执行任务':data.owner==='self'?'已接管 · 按住行驶':data.owner==='other'?'其他页面持有控制权。':'已连接，请点击接管。'),Boolean(data.reason));
      const t=data.telemetry||{},fresh=data.telemetry_fresh,known=value=>typeof value==='number'&&Number.isFinite(value);
      get('robot-speed').textContent=fresh&&known(t.vx)?`${t.vx.toFixed(2)} m/s`:'未知';
      get('robot-battery').textContent=fresh&&known(t.battery_pct)?`${t.battery_pct.toFixed(0)} %`:fresh&&known(t.v)?`${t.v.toFixed(2)} V`:'未知';
      get('robot-motion').textContent=data.estop?'急停锁定':!fresh?'遥测过期':t.hardware_estop===true?'硬件急停':known(t.vx)&&known(t.wz)?Math.abs(t.vx)>.01||Math.abs(t.wz)>.01?'运动中':'静止':'未知';
      get('robot-serial-rtt').textContent=isDemo?'模拟回执':fresh&&known(data.serial_rtt_ms)?`${data.serial_rtt_ms} ms`:'未知';
      get('robot-age').textContent=known(data.telemetry_age_ms)?`${data.telemetry_age_ms} ms`:'未知';
      get('robot-ack').textContent=`${isDemo?'模拟':'底盘'}最近确认序号：${data.ack_seq??'无'}`;
      if(fresh&&[t.x,t.y,t.th].every(known)){
        pose=t;if(!trail.length||Math.hypot(t.x-trail.at(-1)[0],t.y-trail.at(-1)[1])>.002){trail.push([t.x,t.y]);if(trail.length>1000)trail.shift();}
        draw();get('robot-pose').textContent=`${isDemo?'模拟':'里程计'} x ${t.x.toFixed(2)} m / y ${t.y.toFixed(2)} m / θ ${t.th.toFixed(2)} rad · 非导航地图`;
      }else get('robot-pose').textContent='位置数据过期 · 历史轨迹';
    };
    socket.onerror=()=>{lastError='WebSocket 连接失败，请检查服务是否已启动以及接口版本。';info(lastError,true);};
    socket.onclose=disconnected;
  };
  function draw(){
    const canvas=get('robot-map'),ctx=canvas.getContext('2d'),w=canvas.width,h=canvas.height,p=pose||{x:0,y:0,th:0};
    ctx.clearRect(0,0,w,h);ctx.fillStyle='#081422';ctx.fillRect(0,0,w,h);ctx.strokeStyle='#18364a';ctx.lineWidth=1;
    for(let x=(w/2-p.x*scale)%scale;x<w;x+=scale){ctx.beginPath();ctx.moveTo(x,0);ctx.lineTo(x,h);ctx.stroke();}
    for(let y=(h/2+p.y*scale)%scale;y<h;y+=scale){ctx.beginPath();ctx.moveTo(0,y);ctx.lineTo(w,y);ctx.stroke();}
    ctx.strokeStyle=demo()?'#b58bfa':'#40dbe7';ctx.lineWidth=2;ctx.beginPath();trail.forEach(([x,y],i)=>ctx[i?'lineTo':'moveTo'](w/2+(x-p.x)*scale,h/2-(y-p.y)*scale));ctx.stroke();
    const target=window.agentVehicleTask?.target;
    if(demo()&&target){const x=w/2+(target.x-p.x)*scale,y=h/2-(target.y-p.y)*scale;ctx.strokeStyle='#f5d680';ctx.beginPath();ctx.arc(x,y,7,0,Math.PI*2);ctx.stroke();ctx.fillStyle='#f5d680';ctx.fillText(target.target_id,x+10,y-8);}
    if(pose){ctx.save();ctx.translate(w/2,h/2);ctx.rotate(-p.th);ctx.fillStyle='#4ad6e5';ctx.shadowBlur=12;ctx.shadowColor='#3dd9e8';ctx.fillRect(-12,-8,24,16);ctx.shadowBlur=0;ctx.fillStyle='#9ab4d0';for(const x of [-9,5])for(const y of [-12,8])ctx.fillRect(x,y,7,4);ctx.fillStyle='#0a263a';ctx.fillRect(-4,-5,10,10);ctx.fillStyle='#fff2a4';ctx.fillRect(10,-6,3,3);ctx.fillRect(10,3,3,3);ctx.restore();}
    ctx.font='12px Consolas, monospace';ctx.fillStyle='#6fa4b9';ctx.fillText(`${demo()?'SIMULATION':'ODOMETRY'} / 1 m GRID`,12,20);
    if(!pose){ctx.fillStyle='#7194ac';ctx.textAlign='center';ctx.fillText('等待位置数据 / WAITING FOR TELEMETRY',w/2,h/2);ctx.textAlign='start';}
  }
  get('map-zoom-in').onclick=()=>{scale=Math.min(240,scale*1.5);draw();get('map-zoom-in').disabled=scale>=240;get('map-zoom-out').disabled=false;};
  get('map-zoom-out').onclick=()=>{scale=Math.max(15,scale/1.5);draw();get('map-zoom-out').disabled=scale<=15;get('map-zoom-in').disabled=false;};
  get('map-clear').onclick=()=>{trail.length=0;draw();log('已清除本页历史轨迹，未重置底盘坐标');};
  modeChanged();diagnose(false);
})();
