"use strict";
const el = id => document.getElementById(id);
const names = {cup:"杯子", mug:"马克杯", bottle:"瓶子", robot:"机器人", "water bottle":"水瓶", "plastic bottle":"塑料瓶"};
const sides = {left:"左侧", center:"中间", right:"右侧", unknown:"未知"};
const colors = new Map(Object.entries({
  white:"白色", black:"黑色", gray:"灰色", grey:"灰色", "dark gray":"深灰色", "dark grey":"深灰色",
  red:"红色", yellow:"黄色", green:"绿色", blue:"蓝色", "dark blue":"深蓝色", unknown:"未知"
}));
const timecode = n => [Math.floor(n/60),Math.floor(n%60)].map(x=>String(x).padStart(2,"0")).join(":") +
  (n%1?"."+Math.round(n%1*10):"");
let config, current, fileURL, record, pending=false;
const question = el("question");

function controls() {
  el("run").disabled = pending || !current || !question.value.trim();
  el("upload").disabled = pending || !config;
  question.disabled = pending;
  for (const button of el("film").children) button.disabled=pending;
}
function tabs(showJSON) {
  el("content").hidden=showJSON;
  el("json").hidden=!showJSON;
  el("raw").setAttribute("aria-pressed", String(showJSON));
  el("visual").setAttribute("aria-pressed", String(!showJSON));
}
function clear(message="待分析") {
  record=null;
  el("status").textContent=message;
  el("report").hidden=true;
  el("placeholder").hidden=false;
  el("error").hidden=true;
}
function fail(message) {
  clear("待处理");
  el("error").hidden=false;
  el("error").textContent=message;
}
function show(data, archived=false) {
  record=data;
  el("error").hidden=true;
  el("status").textContent=archived?"历史结果 · 回放":"本次推理";
  el("report").hidden=false;
  el("placeholder").hidden=true;
  const {answer,objects,uncertain}=data.result;
  el("answer").textContent=answer;
  el("count").textContent=objects.length;
  const body=el("objects");
  body.replaceChildren();
  for (const obj of objects) {
    const row=body.insertRow();
    const label=obj.name.toLowerCase();
    const color=colors.get(obj.color.toLowerCase()) || obj.color;
    for (const value of [Object.hasOwn(names,label)?names[label]:obj.name,color,sides[obj.position]]) {
      row.insertCell().textContent=value;
    }
  }
  if (!objects.length) {
    const cell=body.insertRow().insertCell();
    cell.colSpan=3;
    cell.textContent="模型未列出物体";
  }
  el("uncertain").textContent=uncertain.join("；") || "模型未报告不确定项";
  if (el("photo").naturalWidth && el("photo").naturalWidth < 400) {
    el("uncertain").textContent+="。原始画面分辨率较低，建议对照清晰原图复核。";
  }
  el("json").textContent=JSON.stringify(data,null,2);
  el("model").textContent=data.model+" · "+new Date(data.created_at).toLocaleString("zh-CN",{hour12:false});
  el("latency").textContent=(data.latency_ms/1000).toFixed(2)+" 秒";
  tabs(false);
}

function select(item) {
  if (pending || !config) return;
  if (fileURL) URL.revokeObjectURL(fileURL);
  current=item;
  clear();
  for (const btn of el("film").children) btn.setAttribute("aria-pressed", String(btn.dataset.id===item.id));
  el("empty").hidden=true;
  el("title").textContent=item.title;
  el("source").textContent=item.file?"本地图片":item.source+"　"+timecode(item.seconds);
  el("dimensions").hidden=true;
  el("photo").hidden=false;
  fileURL=item.file?URL.createObjectURL(item.file):null;
  el("photo").src=fileURL || item.url;
  if (item.record && item.record.question===question.value) show(item.record,true);
  controls();
}
function upload(file) {
  if (!file || pending || !config) return;
  if (file.size>8388608 || !["image/png","image/jpeg","image/webp"].includes(file.type)) {
    fail("请选择 8 MB 以内的 JPEG、PNG 或 WebP 图片");
    return;
  }
  select({file,title:file.name});
}
el("photo").onload=()=>{
  const img=el("photo");
  el("dimensions").textContent=img.naturalWidth+" × "+img.naturalHeight;
  el("dimensions").hidden=false;
  if (current?.record && record===current.record) show(record,true);
};
el("photo").onerror=()=>{
  el("photo").hidden=true;
  el("empty").hidden=false;
  current=null;
  fail("图片读取失败，请重新选择");
  controls();
};
el("upload").onclick=()=>el("file").click();
el("file").onchange=e=>{upload(e.target.files[0]);e.target.value="";};
el("stage").ondragover=e=>e.preventDefault();
el("stage").ondrop=e=>{e.preventDefault();upload(e.dataTransfer.files[0]);};
question.oninput=()=>{clear();controls();};
el("visual").onclick=()=>tabs(false);
el("raw").onclick=()=>tabs(true);
el("save").onclick=()=>{
  if (!record) return;
  const link=document.createElement("a");
  link.href=URL.createObjectURL(new Blob([JSON.stringify(record,null,2)],{type:"application/json"}));
  link.download="auditbot-"+record.image_sha256.slice(0,12)+".json";
  link.click();
  setTimeout(()=>URL.revokeObjectURL(link.href),1000);
};
el("run").onclick=async()=>{
  if (pending || !current) return;
  if (config.remote && !confirm("本次会把当前图片和问题发送到 "+config.host+"。确认有权发送并继续？")) return;
  const data=new FormData();
  if (current.file) data.append("image",current.file);
  else data.append("sample",current.id);
  data.append("question",question.value.trim());
  if (config.remote) data.append("consent","yes");
  pending=true;
  clear("分析中…");
  el("placeholder").textContent="正在读取图片并等待模型回答…";
  controls();
  try {
    const res=await fetch("/api/analyze",{method:"POST",headers:{"X-AuditBot":"image"},body:data});
    const value=await res.json();
    if (!res.ok) throw Error(value.error || "分析请求失败");
    show(value);
  } catch(e) { fail(e.message); }
  finally {
    pending=false;
    el("placeholder").textContent="选择图片并提出问题后，这里会显示回答、物体列表和不确定项。";
    controls();
  }
};
async function init() {
  controls();
  const res=await fetch("/api/session");
  if (!res.ok) throw Error("无法读取样本");
  config=await res.json();
  el("endpoint").textContent=(config.remote?"远程接口":"本地接口")+"　/　"+config.model;
  el("note").textContent=config.remote?"确认后发送至 "+config.host:"图片仅在本机处理";
  question.value=config.question;
  for (const item of config.samples) {
    const btn=document.createElement("button"), thumb=document.createElement("img");
    thumb.src=item.url;
    thumb.alt="";
    btn.dataset.id=item.id;
    btn.append(thumb,item.title);
    btn.onclick=()=>select(item);
    el("film").append(btn);
  }
  const start=config.samples.find(x=>x.id==="detail")||config.samples[0];
  if (start) select(start);
  controls();
}
init().catch(e=>fail(e.message));
