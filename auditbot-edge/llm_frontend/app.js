/* 本地 LLM 工作台：所有密钥与供应商请求均由后端处理。
 * 对话记录仅在当前页面保存；每次请求由后端重新读取语义清单。 */
const $ = id => document.getElementById(id);
const groups = {person:'人员 · person', handheld:'随身物品 · cup / bottle / backpack', furniture:'家具 · chair / table'};
let busy = false;
let chatAbort = null;
let stoppedByUser = false;
$('stop-generation').onclick=()=>{stoppedByUser=true;chatAbort?.abort();};
const welcomeTemplate = $('messages').innerHTML;
let savedKeyStatus = '未设置';
function keyStatus(){
  $('key').textContent=$('api-key').value.trim()?'已填写 · 待保存':savedKeyStatus;
}
$('api-key').addEventListener('input',keyStatus);
$('save-key').onclick=()=>task($('save-key'),async()=>{
  const key=$('api-key').value.trim();
  if(!key){notice('config-result','请先在 API Key 输入框粘贴密钥。',true);return;}
  try{
    const data=await api('/api/llm/key','PUT',{api_key:key});
    if(!data.key_present)throw new Error('后端未确认密钥，请确认当前服务已更新。');
    if($('api-key').value.trim()===key)$('api-key').value='';
    savedKeyStatus='已保存 · 本机文件';keyStatus();
    notice('config-result','密钥已保存。');
  }catch(e){notice('config-result',e.message,true);}
});
async function api(path, method='GET', body) {
  const headers=body ? {'Content-Type':'application/json'} : {};
  if(window.robotControlToken)headers.Authorization=`Bearer ${window.robotControlToken}`;
  let response;
  try {response = await fetch(path, {method, headers, body:body ? JSON.stringify(body) : undefined, signal:AbortSignal.timeout(path==='/api/agent/run'?100000:50000)});}
  catch(error){throw new Error(error.name==='TimeoutError'?'请求超时，请检查模型服务或本地后端。':'无法连接本地服务，请确认启动终端仍在运行。');}
  let data;try{data=await response.json();}catch{throw new Error(`服务返回异常内容（HTTP ${response.status}），请检查启动日志。`);}
  if (!response.ok) throw new Error(typeof data.detail === 'string' ? data.detail : '输入格式不正确，请检查字段与数值。');
  return data;
}
async function task(button, work) {
  if(button.disabled)return;
  const label=button.textContent;button.disabled=true;button.textContent='处理中…';
  try{return await work();}finally{button.disabled=false;button.textContent=label;}
}
function download(name, data){const url=URL.createObjectURL(new Blob([JSON.stringify(data,null,2)],{type:'application/json;charset=utf-8'}));const link=document.createElement('a');link.href=url;link.download=name;document.body.append(link);link.click();link.remove();setTimeout(()=>URL.revokeObjectURL(url),1000);}
function notice(id, text='', error=false) { $(id).textContent=text; $(id).classList.toggle('error',error); }
function status(data) {
  $('base').value=data.base_url; $('model').value=data.model;
  savedKeyStatus=data.key_present?(data.key_source==='file'?'已保存 · 本机文件':data.key_source==='session'?'已设置 · 本次服务会话':'已设置 · 环境变量'):'未设置';keyStatus();
  $('connection').textContent=data.configured?'配置就绪 · 待测试':'尚未完成配置';
  $('connection').classList.toggle('ready',data.configured);
}
async function saveModel(){
  const payload={base_url:$('base').value,model:$('model').value};
  const key=$('api-key').value.trim();if(key)payload.api_key=key;
  const data=await api('/api/llm/config','POST',payload);
  if(key&&!data.key_present)throw new Error('密钥未保存，请刷新后点击“保存密钥”。');
  if($('api-key').value.trim()===key)$('api-key').value='';status(data);return data;
}
function el(tag, text, cls) {const node=document.createElement(tag); node.textContent=text; if(cls)node.className=cls; return node;}
function world(data) {
  $('map-summary').textContent=data.loaded?`${data.objects.length} 个目标 · 已读取本地文件`:'未导入 · 当前上下文为空';
  $('count').textContent=data.objects.length;
  $('objects').replaceChildren();
  if (!data.objects.length) $('objects').append(el('p','还没有目标记录。','hint'));
  const states={fresh:'有效期内',stale:'已过期',unknown:'待确认',future:'时间异常'};
  for (const obj of data.objects) {
    const row=el('div','','object'), head=el('div','','object-head');
    head.append(el('strong',obj.label),el('span',states[obj.state] || obj.state,`state ${obj.state}`));
    row.append(head,el('div',`(${obj.x}, ${obj.y}) m · 置信度 ${Math.round(obj.conf*100)}%`),el('div',`观测 ${obj.n_obs} 次 · ${obj.age_s} 秒前`,'small'));
    $('objects').append(row);
  }
}
for(const [key,label] of Object.entries(groups)) {
  const row=el('div','','rule'), lab=el('label',label); lab.htmlFor=`tau-${key}`;
  const tau=document.createElement('input'); Object.assign(tau,{id:`tau-${key}`,type:'number',min:'0.1',max:'31536000',step:'any',placeholder:'有效期（秒），留空表示不设置'});
  const basis=document.createElement('input'); Object.assign(basis,{id:`basis-${key}`,type:'text',maxLength:500,placeholder:'实测依据，例如：记录的移动间隔'}); basis.setAttribute('aria-label',`${label}的实测依据`);
  row.append(lab,tau,basis); $('rule-fields').append(row);
}
$('config').addEventListener('submit',async event=>{
  event.preventDefault();await task(event.submitter||$('config').querySelector('[type="submit"]'),async()=>{try{await saveModel();notice('config-result','配置已保存。');}catch(e){notice('config-result',e.message,true);}});
});
$('test').onclick=async()=>{
  if(!$('config').reportValidity())return;
  $('test').disabled=true;$('llm-test-detail').hidden=true; notice('config-result','正在测试…');
  try{await saveModel();const data=await api('/api/llm/test','POST');$('connection').textContent='LLM 链路已验证';$('connection').classList.add('ready');notice('config-result',`完整链路通过 · ${data.elapsed_ms} ms`);$('llm-test-output').textContent=[...(data.checks||[]).map(x=>'✓ '+x),`模型：${data.model}`,`耗时：${data.elapsed_ms} ms`,'模型原始回复：',data.content].join('\n');$('llm-test-detail').hidden=false;$('llm-test-detail').open=true;}catch(e){notice('config-result',e.message,true);$('connection').textContent='模型测试未通过';$('connection').classList.remove('ready');}finally{$('test').disabled=false;}
};
$('refresh').onclick=()=>task($('refresh'),async()=>{try{world(await api('/api/semantic-map'));notice('map-result','场景已刷新。');}catch(e){notice('map-result',e.message,true);}});
$('map-template').onclick=()=>{download('semantic_map.example.json',{objects:[{label:'cup',x:1,y:.4,conf:.88,n_obs:1,last_seen:'2000-01-01T00:00:00Z'}],metadata:{source:'FORMAT_EXAMPLE_ONLY',note:'仅供格式参考，不是真实观测。请替换为传感器数据。'}});notice('map-result','示例已下载。');};
$('map-export').onclick=()=>task($('map-export'),async()=>{try{const data=await api('/api/semantic-map');download('semantic_map.json',{objects:data.objects.map(({label,x,y,conf,n_obs,last_seen})=>({label,x,y,conf,n_obs,last_seen})),metadata:data.metadata});notice('map-result',`已导出 ${data.objects.length} 条记录。`);}catch(e){notice('map-result',e.message,true);}});
$('file').onchange=async()=>{
  const file=$('file').files[0]; if(!file)return;$('file').disabled=true;notice('map-result','正在校验并导入…');
  try{if(file.size>512000)throw new Error('文件不能超过 500 KB。');world(await api('/api/semantic-map','PUT',{json_text:await file.text()}));notice('map-result','场景已导入。');}catch(e){notice('map-result',e.message,true);}finally{$('file').value='';$('file').disabled=false;}
};
$('rules').onsubmit=async event=>{
  event.preventDefault(); const rules={};
  try{for(const key of Object.keys(groups)){const tau=$(`tau-${key}`).value,basis=$(`basis-${key}`).value.trim();if(tau){if(!basis)throw new Error('请填写每个有效期的实测依据。');rules[key]={tau_s:Number(tau),basis};}else if(basis)throw new Error('填写依据后也需要填写有效期。');}world(await api('/api/semantic-rules','PUT',rules));notice('rule-result','有效期已保存。');}catch(e){notice('rule-result',e.message,true);}
};
function message(role,text,error=false){$('welcome')?.remove();const row=el('article','',`message ${role}${error?' error':''}`);row.append(el('div',role==='user'?'你':'助手','role'),el('div',text,'content'));$('messages').append(row);row.scrollIntoView({block:'nearest'});return row;}
function renderAnswer(data){
  let parsed;try{parsed=JSON.parse(data.content.replace(/^```(?:json)?\s*/i,'').replace(/\s*```$/,''));}catch{/* 非 JSON 回答仍如实显示，不伪造解析成功。 */}
  const row=message('assistant',parsed && typeof parsed.reply==='string'?parsed.reply:data.content);
  if(parsed && typeof parsed==='object' && !Array.isArray(parsed)){
    if(typeof parsed.reason==='string')row.append(el('p',`依据：${parsed.reason}`));
    if(Array.isArray(parsed.steps)){const list=document.createElement('ol');for(const step of parsed.steps)list.append(el('li',typeof step==='string'?step:JSON.stringify(step)));row.append(list);}
    const detail=document.createElement('details');detail.append(el('summary','查看模型原始输出'),el('pre',data.content));row.append(detail);
  }
  row.append(el('div',`${data.model} · ${data.first_token_ms!==undefined?'首段 '+data.first_token_ms+' ms · ':''}总计 ${data.elapsed_ms} ms · 未执行车辆动作`,'meta'));row.scrollIntoView({block:'nearest'});
}
async function readChatStream(instruction,onEvent,signal){
  const headers={'Content-Type':'application/json'};
  if(window.robotControlToken)headers.Authorization=`Bearer ${window.robotControlToken}`;
  const response=await fetch('/api/llm/chat/stream',{method:'POST',headers,body:JSON.stringify({message:instruction}),signal});
  if(!response.ok){let data;try{data=await response.json();}catch{}throw new Error(typeof data?.detail==='string'?data.detail:`对话请求失败 HTTP ${response.status}`);}
  if(!response.body)throw new Error('当前浏览器没有可用的流式响应，请更新浏览器。');
  const reader=response.body.getReader(),decoder=new TextDecoder();let buffer='';
  try{
    while(true){
      const {value,done}=await reader.read();buffer+=decoder.decode(value,{stream:!done});buffer=buffer.replace(/\r\n/g,'\n');
      let boundary;
      while((boundary=buffer.indexOf('\n\n'))!==-1){
        const frame=buffer.slice(0,boundary);buffer=buffer.slice(boundary+2);
        const data=frame.split('\n').filter(line=>line.startsWith('data:')).map(line=>line.slice(5).trimStart()).join('\n');
        if(!data)continue;
        let parsed;try{parsed=JSON.parse(data);}catch{throw new Error('流式响应格式异常，已保留部分内容。');}
        if(parsed.type==='error')throw new Error(parsed.detail);
        onEvent(parsed);
        if(parsed.type==='done')return;
      }
      if(done)throw new Error('连接提前结束，回复尚未完成。');
    }
  }finally{await reader.cancel().catch(()=>{});reader.releaseLock();}
}
$('chat').onsubmit=async event=>{
  event.preventDefault();const instruction=$('instruction').value.trim();if(busy||!instruction)return;
  if($('dialog-mode').value==='agent'){
    if(window.runAgentInstruction)await window.runAgentInstruction(instruction);
    else $('request-state').textContent='Agent 模块未加载，请刷新页面。';
    return;
  }
  busy=true;stoppedByUser=false;chatAbort=new AbortController();$('stop-generation').hidden=false;$('send').disabled=true;$('clear').disabled=true;$('request-state').textContent='正在连接模型，等待首段回复…';message('user',instruction);$('instruction').value='';
  const row=message('assistant','等待模型回复…');const content=row.children[1];let accumulated='';let completed=false;
  const timer=setTimeout(()=>chatAbort?.abort(),185000);
  try{
    await readChatStream(instruction,data=>{
      if(data.type==='context')world(data.world);
      if(data.type==='delta'){accumulated+=data.text;content.textContent=accumulated;$('request-state').textContent=`正在生成 · 首段 ${data.first_token_ms} ms`;row.scrollIntoView({block:'nearest'});}
      if(data.type==='done'){completed=true;row.remove();renderAnswer({...data,content:accumulated});$('request-state').textContent=`生成完成 · 首段 ${data.first_token_ms} ms · 总计 ${data.elapsed_ms} ms`;}
    },chatAbort.signal);
  }catch(e){
    const detail=stoppedByUser?'已停止生成，以下为未完成的部分回复。':e.name==='AbortError'?'请求达到总时限，已停止等待。':e.message||'连接失败';
    if(!accumulated)content.textContent=detail;else row.append(el('p',detail,'notice error'));
    row.classList.add('error');$('request-state').textContent=stoppedByUser?'已停止生成':'生成未完成，可重试';
    if(!$('instruction').value)$('instruction').value=instruction;
  }finally{clearTimeout(timer);chatAbort=null;busy=false;$('stop-generation').hidden=true;$('send').disabled=false;$('clear').disabled=false;}
};
$('instruction').onkeydown=event=>{if(event.key==='Enter'&&!event.shiftKey&&!event.isComposing){event.preventDefault();$('chat').requestSubmit();}};
$('messages').addEventListener('click',event=>{const button=event.target.closest('[data-prompt]');if(button){$('instruction').value=button.dataset.prompt;$('instruction').focus();$('request-state').textContent='指令已填入，点击发送开始解析。';}});
$('clear').onclick=()=>{$('messages').innerHTML=welcomeTemplate;$('request-state').textContent='记录已清空，可重新选择快捷指令。';};
$('chat-export').onclick=()=>{const records=[...$('messages').querySelectorAll('.message')].map(node=>({role:node.classList.contains('user')?'user':'assistant',content:node.innerText}));if(!records.length){$('request-state').textContent='暂无对话记录，发送指令后再导出。';return;}download('llm-conversation.json',{exported_at:new Date().toISOString(),records});$('request-state').textContent=`已导出 ${records.length} 条对话记录。`;};
async function init(){
  const results=await Promise.allSettled([api('/api/llm/status'),api('/api/semantic-map')]);
  if(results[0].status==='fulfilled')status(results[0].value);else{notice('config-result',results[0].reason.message,true);$('connection').textContent='服务读取失败';}
  if(results[1].status==='fulfilled'){const data=results[1].value;world(data);for(const key of Object.keys(groups)){const rule=data.rules[key];if(rule){$(`tau-${key}`).value=rule.tau_s;$(`basis-${key}`).value=rule.basis;}}}else notice('map-result',results[1].reason.message,true);
}
init();
window.addEventListener('robot-authenticated',()=>{notice('config-result');notice('map-result');init();});
