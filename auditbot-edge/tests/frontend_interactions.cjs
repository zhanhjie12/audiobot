/* 无浏览器依赖的事件处理单元测试：执行实际前端脚本，以 DOM/网络替身验证按钮。
 * 不替代浏览器布局、触控和视觉验收。运行 node tests/frontend_interactions.cjs。 */
const assert=require('node:assert/strict');
const fs=require('node:fs');
const vm=require('node:vm');
const path=require('node:path');
const root=path.join(__dirname,'..','llm_frontend');
const html=fs.readFileSync(path.join(root,'index.html'),'utf8');

function environment(){
  class Element {
    constructor(){this.disabled=false;this.value='';this.textContent='';this.innerHTML='';this.children=[];this.dataset={};this.events={};this.hidden=false;this.checked=false;this.width=640;this.height=220;const values=new Set();this.classList={add:x=>values.add(x),remove:x=>values.delete(x),contains:x=>values.has(x),toggle:(x,on)=>on?values.add(x):values.delete(x)};}
    addEventListener(name,callback){this.events[name]=callback;}
    append(...children){for(const child of children){child.parent=this;this.children.push(child);}}
    prepend(child){child.parent=this;this.children.unshift(child);}
    replaceChildren(...children){this.children=[];this.append(...children);}
    remove(){if(this.parent)this.parent.children=this.parent.children.filter(x=>x!==this);}
    get lastChild(){return this.children.at(-1);}
    setAttribute(name,value){this[name]=value;}
    getContext(){return new Proxy({}, {get:()=>()=>{},set:()=>true});}
    setPointerCapture(){}
    focus(){this.focused=true;}
    scrollIntoView(){}
    reportValidity(){return true;}
    click(){this.onclick?.();}
    querySelector(){return this.submitter;}
    querySelectorAll(){return [];}
  }
  const elements=new Map([...html.matchAll(/\bid="([^"]+)"/g)].map(m=>[m[1],new Element()]));
  const drive=[...html.matchAll(/data-drive="([^"]+)"/g)].map(m=>{const e=new Element();e.dataset.drive=m[1];return e;});
  const modes=['real','demo'].map(value=>Object.assign(new Element(),{value,checked:value==='real'}));
  const document={body:new Element(),hidden:false,events:{},
    getElementById:id=>elements.get(id)||null,
    querySelectorAll:s=>s==='[data-drive]'?drive:s==='[name="control-mode"]'?modes:[],
    querySelector:s=>s==='[name="control-mode"]:checked'?modes.find(x=>x.checked):null,
    createElement:()=>new Element(),addEventListener(name,cb){this.events[name]=cb;}};
  elements.get('drive-speed').value='.12';
  elements.get('messages').innerHTML='<div id="welcome">quick prompts</div>';
  for(const name of ['config','rules'])elements.get(name).submitter=new Element();
  const requests=[],downloads=[],intervals=new Map();let timer=0;
  class Socket {
    static OPEN=1;
    constructor(url){this.url=url;this.readyState=0;this.sent=[];Socket.last=this;}
    send(data){this.sent.push(JSON.parse(data));}
    close(){this.readyState=3;this.onclose?.();}
    open(){this.readyState=1;this.onopen();}
    receive(data){this.onmessage({data:JSON.stringify(data)});}
  }
  const context={document,WebSocket:Socket,location:{protocol:'http:',host:'localhost:8001',origin:'http://localhost:8001'},
    console,Blob,Date,JSON,Math,Number,Boolean,Map,Set,Event,AbortSignal,AbortController,TextDecoder,performance,
    URL:{createObjectURL:blob=>{downloads.push(blob);return 'blob:test';},revokeObjectURL(){}},
    setTimeout:()=>++timer,clearTimeout(){},setInterval:cb=>{intervals.set(++timer,cb);return timer;},clearInterval:id=>intervals.delete(id),
    fetch:async(url,options={})=>{requests.push({url,options});if(url==='/api/llm/chat/stream'){const raw=new TextEncoder().encode('data: '+JSON.stringify({type:'delta',text:'reply',first_token_ms:2})+'\n\ndata: '+JSON.stringify({type:'done',model:'test',elapsed_ms:5,first_token_ms:2})+'\n\n');let index=0;return {ok:true,body:{getReader:()=>({read:async()=>index<raw.length?{value:raw.slice(index,index+=3),done:false}:{done:true},cancel:async()=>{},releaseLock(){}})}};}return {ok:true,json:async()=>url==='/connection-info'?{mode:'disabled',token_configured:false,serial_connected:false,reason:'not configured'}:url.includes('semantic')?{objects:[],metadata:{},rules:{},loaded:false}:url==='/api/llm/chat'?{content:'{"reply":"test reply"}',elapsed_ms:5,model:'mock',world:{objects:[],metadata:{},rules:{}}}:{base_url:'https://example.test/v1',model:'test',key_present:true,key_source:'session',configured:true}};},
    events:{},addEventListener(name,cb){this.events[name]=cb;},dispatchEvent(event){this.events[event.type]?.();}};
  context.window=context;vm.createContext(context);
  return {context,elements,drive,modes,Socket,requests,downloads,run:name=>vm.runInContext(fs.readFileSync(path.join(root,name),'utf8'),context)};
}
const flush=()=>new Promise(resolve=>setImmediate(resolve));
const event={preventDefault(){},button:0,pointerId:1};
(async()=>{
  const env=environment(),g=id=>env.elements.get(id);
  env.run('direct.js');await flush();
  assert.equal(g('robot-disconnect').disabled,true);
  assert(env.drive.every(b=>b.disabled));
  env.modes[0].checked=false;env.modes[1].checked=true;env.modes[1].onchange();
  assert.equal(g('robot-token').disabled,true);
  await g('robot-connect').onsubmit(event);
  const ws=env.Socket.last;assert(ws.url.endsWith('/ws/demo'));ws.open();
  const state={type:'state',mode:'simulation',challenge:'abc',ready:true,owner:null,estop:false,serial_connected:true,telemetry_fresh:true,telemetry:{vx:0,wz:0,x:0,y:0,th:0,battery_pct:80},telemetry_age_ms:0,ack_seq:1};
  ws.receive(state);assert.equal(g('robot-claim').disabled,false);assert.equal(env.context.robotControlToken,undefined);
  g('robot-claim').onclick();assert.equal(ws.sent.at(-1).type,'claim');
  ws.receive({...state,owner:'self'});assert(env.drive.every(b=>!b.disabled));
  env.drive[0].events.pointerdown(event);assert.equal(ws.sent.at(-1).type,'drive');assert.equal(ws.sent.at(-1).vx,.12);
  env.drive[0].events.pointerup();assert.equal(ws.sent.at(-1).type,'stop');
  g('drive-speed').value='.2';env.drive[0].events.pointerdown(event);assert.equal(ws.sent.at(-1).vx,.2);
  env.context.events.blur();assert.equal(ws.sent.at(-1).type,'stop');
  g('robot-estop').onclick();assert.equal(ws.sent.at(-1).type,'estop');
  ws.receive({...state,owner:'self',estop:true,ready:false,reason:'locked'});assert(env.drive.every(b=>b.disabled));assert.equal(g('robot-reset').disabled,false);
  g('robot-reset').onclick();assert.equal(ws.sent.at(-1).type,'reset');
  g('map-zoom-in').onclick();g('map-zoom-out').onclick();g('map-clear').onclick();
  ws.receive({type:'error',detail:'specific rejection'});ws.close();assert(g('robot-result').textContent.includes('specific rejection'));
  assert.equal(g('robot-disconnect').disabled,true);
  console.log('PASS direct UI: mode, connect, claim, hold, speed, release, blur, estop, reset, map, error persistence');

  const app=environment(),a=id=>app.elements.get(id);app.run('app.js');await flush();
  a('clear').onclick();assert(a('messages').innerHTML.includes('quick prompts'));
  a('messages').events.click({target:{closest:()=>({dataset:{prompt:'test prompt'}})}});assert.equal(a('instruction').value,'test prompt');
  a('map-template').onclick();assert.equal(app.downloads.length,1);
  await a('map-export').onclick();assert.equal(app.downloads.length,2);
  await a('refresh').onclick();assert.equal(a('refresh').disabled,false);
  a('api-key').value='test-browser-key';
  await a('config').events.submit({...event,submitter:a('config').submitter});assert(app.requests.some(r=>r.url==='/api/llm/config'&&r.options.method==='POST'&&JSON.parse(r.options.body).api_key==='test-browser-key'));assert.equal(a('api-key').value,'');
  await a('test').onclick();assert(app.requests.some(r=>r.url==='/api/llm/test'));
  a('instruction').value='test';await a('chat').onsubmit(event);assert(app.requests.some(r=>r.url==='/api/llm/chat/stream'));assert.equal(a('send').disabled,false);
  a('chat-export').onclick();assert(a('request-state').textContent.length>0);
  console.log('PASS LLM UI: save, test, refresh, template, export, prompt after clear, chat request, button recovery');
  app.context.crypto=require('node:crypto').webcrypto;
  app.context.agentSession='session-ui';
  let agentTask={task_id:'task-ui',target:{target_id:'cup-001'},status:'awaiting_confirmation',source:'simulation',progress:0,report:'waiting'};
  app.context.fetch=async(url,options={})=>{
    app.requests.push({url,options});
    if(url==='/api/agent/confirm')agentTask={...agentTask,status:'running'};
    if(url==='/api/agent/cancel')agentTask={...agentTask,status:'cancelled',report:'cancelled'};
    return {ok:true,json:async()=>url==='/api/agent/confirm'||url==='/api/agent/cancel'?agentTask:{task:agentTask,trace:[{tool:'get_robot_status',result:{ready:true}}],reply:'confirm',scene:{objects:[{target_id:'cup-001',label:'cup',state:'fresh'}]}}};
  };
  app.run('agent.js');await flush();
  await app.context.runAgentInstruction('go to cup');
  assert(app.requests.some(r=>r.url==='/api/agent/run'&&JSON.parse(r.options.body).session_id==='session-ui'));
  assert.equal(a('agent-confirm').disabled,false);
  await a('agent-confirm').onclick();assert.equal(a('agent-confirm').disabled,true);assert.equal(a('agent-cancel').disabled,false);
  await a('agent-cancel').onclick();assert.equal(a('agent-cancel').disabled,true);
  assert.equal(agentTask.status,'cancelled');
  console.log('PASS Agent UI: instruction, session routing, confirmation, cancellation, task status');
})().catch(error=>{console.error(error);process.exitCode=1;});
