/* 任务状态以执行器结果为准；模型总结单独展示，不能改变任务终态。 */
(() => {
  const get=id=>document.getElementById(id);
  let taskData=null,planning=false,polling=false,lastSession=null,seenResult='',requestId=null;
  const labels={awaiting_confirmation:'等待确认',running:'执行中',succeeded:'已完成',failed:'失败',cancelled:'已取消'};
  const names={get_robot_status:'读取小车状态',get_semantic_map:'查询目标',inspect_scene:'重新观察',navigate_to_target:'准备导航',get_task_status:'查询进度',cancel_task:'取消任务',execution_result:'执行器结果'};
  function notice(text,error=false){get('agent-notice').textContent=text;get('agent-notice').classList.toggle('error',error);}
  function session(){if(!window.agentSession)throw new Error('请先在上方选择“模拟联调”并连接。');return window.agentSession;}
  function render(data){
    if(data.trace){get('agent-trace').replaceChildren();for(const item of data.trace){const li=document.createElement('li');const failed=item.result?.ok===false;li.textContent=`${failed?'!':'✓'} ${names[item.tool]||item.tool}${failed?'：'+item.result.reason:''}`;get('agent-trace').append(li);}}
    if(data.scene){get('agent-targets').textContent=data.scene.objects.map(obj=>`${obj.target_id} · ${obj.label} · ${obj.state==='fresh'?'有效':'需观察'}`).join(' / ')||'当前没有目标';}
    taskData=data.task||null;
    get('agent-confirm').disabled=!taskData||taskData.status!=='awaiting_confirmation'||planning;
    get('agent-cancel').disabled=!taskData||!['awaiting_confirmation','running'].includes(taskData.status);
    get('agent-state').textContent=taskData?`${labels[taskData.status]||taskData.status} · ${taskData.source==='simulation'?'模拟':'实车'}`:'暂无任务';
    get('agent-progress').value=taskData?.progress||0;
    get('agent-task-info').textContent=taskData?`${taskData.target.target_id} · ${Math.round(taskData.progress*100)}% · ${taskData.report}`:'输入任务，或点击“本地演示”。';
    const evidence=taskData?.evidence;
    const audit=get('agent-audit');
    audit.replaceChildren();
    if(taskData?.audit?.checks){
      const heading=document.createElement('strong');
      heading.textContent=`规划审计：${taskData.audit.ok?'通过':'拒绝'}`;
      audit.append(heading);
      const ruleNames={schema:'工具参数',semantic_target:'目标时效',parameter_domain:'坐标与标签',costmap:'地图边界与障碍',resource:'电量与时间'};
      for(const check of taskData.audit.checks){
        const row=document.createElement('p');
        row.textContent=`${check.ok?'✓':'!'} ${ruleNames[check.rule]||check.rule}${check.ok?'':`：${check.remedy}`}`;
        audit.append(row);
      }
    }
    if(taskData?.report_parts){
      const parts=taskData.report_parts;
      for(const [label,value] of [['结果',parts.outcome],['证据',parts.evidence],['局限',parts.limitations]]){
        const row=document.createElement('p');
        row.textContent=`${label}：${typeof value==='string'?value:JSON.stringify(value)}`;
        audit.append(row);
      }
    }
    get('agent-evidence').textContent=evidence?`停靠误差 ${evidence.distance_to_goal_m} m · 已停止 · 已模拟复核目标`:taskData?.reason||'';
    get('agent-summary').textContent=taskData?.model_summary?`模型总结：${taskData.model_summary}`:'';
    if(taskData&&['succeeded','failed','cancelled'].includes(taskData.status)&&seenResult!==taskData.task_id+taskData.status){seenResult=taskData.task_id+taskData.status;message('assistant',taskData.report);}
  }
  async function refresh(){
    if(polling)return;polling=true;
    try{const id=window.agentSession||'';if(lastSession!==id){lastSession=id;taskData=null;seenResult='';render({task:null,trace:[]});}
      if(id||planning){const data=await api('/api/agent/state?session_id='+encodeURIComponent(id));render(data);}
    }catch(e){notice(e.message,true);}finally{polling=false;}
  }
  window.addEventListener('robot-agent-state',()=>{
    get('agent-demo').disabled=!window.agentSession||planning;
    get('agent-scenario').disabled=!window.agentSession||planning||taskData?.status==='running';
    if(!window.agentSession){taskData=null;render({task:null,trace:[]});notice('实车导航未接入；模拟任务请先连接模拟小车。');}
  });
  window.runAgentInstruction=async instruction=>{
    if(planning)return;planning=true;get('send').disabled=true;get('clear').disabled=true;get('agent-demo').disabled=true;
    get('request-state').textContent='Agent 正在调用工具…';get('instruction').value='';message('user',instruction);notice('正在规划…');
    requestId=crypto.randomUUID();
    try{const result=await api('/api/agent/run','POST',{session_id:window.agentSession||'',request_id:requestId,message:instruction});render(result);message('assistant',result.reply);notice(result.task?.status==='awaiting_confirmation'?'请核对目标后确认执行。':'Agent 本轮处理完成。');}
    catch(e){message('assistant',e.message,true);notice(e.message,true);if(!get('instruction').value)get('instruction').value=instruction;}
    finally{planning=false;get('send').disabled=false;get('clear').disabled=false;get('request-state').textContent='Enter 发送 · Shift + Enter 换行';get('agent-demo').disabled=!window.agentSession;await refresh();}
  };
  async function action(button,work){button.disabled=true;try{await work();}catch(e){notice(e.message,true);}finally{await refresh();get('agent-demo').disabled=!window.agentSession||planning;}}
  get('agent-demo').onclick=()=>action(get('agent-demo'),async()=>{const data=await api('/api/agent/demo','POST',{session_id:session()});render(data);notice(data.reply);});
  get('agent-confirm').onclick=()=>action(get('agent-confirm'),async()=>{const task=await api('/api/agent/confirm','POST',{session_id:session(),task_id:taskData.task_id});render({task});notice('任务已提交执行器。');});
  get('agent-cancel').onclick=()=>action(get('agent-cancel'),async()=>{const task=await api('/api/agent/cancel','POST',{session_id:session(),task_id:taskData.task_id});render({task});notice('任务已取消。');});
  get('agent-scenario').onchange=async()=>{try{const data=await api('/api/agent/scene','POST',{session_id:session(),scenario:get('agent-scenario').value});render({task:taskData,scene:data});notice('模拟场景已切换。');}catch(e){notice(e.message,true);}await refresh();};
  get('dialog-mode').onchange=()=>{get('agent-panel').hidden=get('dialog-mode').value!=='agent';};
  setInterval(refresh,800);
  refresh();
})();
