"use strict";
// Orthographic projection of map-frame observations and sparse landmarks, in metres.
function drawSemanticMap(canvas, points, degrees) {
  const ctx=canvas.getContext("2d"), w=canvas.width, h=canvas.height;
  ctx.fillStyle="#102738";ctx.fillRect(0,0,w,h);
  if(!points.length)return;
  const all=points.flatMap(p=>[p.xyz,...p.views.map(v=>v.observer)]);
  const bounds=[0,1].map(i=>{
    const vals=all.map(x=>x[i]);
    return [Math.min(...vals),Math.max(...vals)];
  });
  const [cx,cy]=bounds.map(([a,b])=>(a+b)/2);
  const radius=Math.max(.6,...all.map(([x,y])=>Math.hypot(x-cx,y-cy)));
  const height=Math.max(.2,...points.map(p=>p.xyz[2]));
  const scale=Math.min(.38*w/radius,.71*h/(1.25*radius+.78*height));
  const t=Math.PI*degrees/180, c=Math.cos(t), s=Math.sin(t);
  function screen([x,y,z=0]){
    return [w/2+scale*(c*(x-cx)-s*(y-cy)),
            h/2+scale*(.78*(height/2-z)-.625*(s*(x-cx)+c*(y-cy)))];
  }
  function line(a,b,color,width=2){
    ctx.strokeStyle=color;ctx.lineWidth=width;ctx.beginPath();
    ctx.moveTo(...screen(a));ctx.lineTo(...screen(b));ctx.stroke();
  }
  function dot(point,color,label,dy){
    const [x,y]=screen(point);
    ctx.fillStyle=color;ctx.beginPath();ctx.arc(x,y,9,0,2*Math.PI);ctx.fill();
    ctx.font="bold 24px system-ui";ctx.textAlign="center";
    ctx.strokeStyle="#102738";ctx.lineWidth=6;ctx.strokeText(label,x,y+dy);ctx.fillText(label,x,y+dy);
  }
  const step=radius>3?1:.5;
  for(let i=-Math.ceil(radius/step);i<=Math.ceil(radius/step);i++){
    line([cx-radius,cy+i*step],[cx+radius,cy+i*step],"#294557");
    line([cx+i*step,cy-radius],[cx+i*step,cy+radius],"#294557");
  }
  for(const p of points){
    const color=p.multi_view?"#4af2d0":"#ffd27b";
    for(const v of p.views)line(v.observer,p.xyz,color,2);
    line(p.xyz.slice(0,2),p.xyz,color,5);
  }
  for(const p of points){
    for(const v of p.views)dot(v.observer,"#cbdfee",v.station,34);
    dot(p.xyz,p.multi_view?"#4af2d0":"#ffd27b",p.id,-20);
  }
  ctx.fillStyle="#bfd1da";ctx.font="20px system-ui";ctx.textAlign="left";
  ctx.fillText("map · "+step+" m / 格",18,30);
}
