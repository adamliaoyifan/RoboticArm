'use strict';
const $ = id => document.getElementById(id);
// Passive Web Lite uses /dashboard. Only the isolated study app mounts this page at /.
if(location.pathname==='/'){
  $('monitor').replaceWith($('plane-study').content);
  const script=document.createElement('script');
  script.src='/render.js';
  script.onload=()=>import('/study.js').then(module=>module.start());
  script.onerror=()=>$('studyStatus').textContent='无法加载绘图组件，请刷新';
  document.head.append(script);
}else{
  $('monitor').hidden=false;
  startDashboard();
}
function startDashboard(){
const ctx = $('view').getContext('2d');
const clock = () => new Date().toLocaleTimeString('zh-CN', {hour12: false});
let paused=false, last={}, displayed=null, reading=false;
function note(id, message, tone=''){
  $(id).textContent=message;
  $(id).className=tone;
}
function overlay(id, message){
  $(id).textContent=message;
  $(id).hidden=!message;
}
for(let i=1;i<=6;i++){
  const item=document.createElement('div');
  item.innerHTML='J'+i+'<b id="j'+i+'">—</b>';
  $('joints').append(item);
}
function drawBoxes(yolo){
  ctx.clearRect(0,0,960,540);
  overlay('wait',!yolo?'等待检测消息':yolo.boxes.length?'':'本帧无检测目标');
  if(!yolo)return;
  const scale=Math.min(960/yolo.width,540/yolo.height);
  const ox=(960-yolo.width*scale)/2, oy=(540-yolo.height*scale)/2;
  ctx.font=(window.innerWidth<600?32:22)+"px sans-serif";
  ctx.lineWidth=3;
  for(const box of yolo.boxes){
    const [x,y,r,b]=box.rect.map(n=>n*scale);
    ctx.strokeStyle=ctx.fillStyle=box.held?'#ffc174':'#63e0c2';
    ctx.strokeRect(x+ox,y+oy,r-x,b-y);
    ctx.fillText(box.name+' '+box.score+'%'+(box.held?' · 保留':''),x+ox,Math.max(y+oy-7,34));
  }
}
function plot(points){
  ctx.clearRect(0,0,960,540);
  let range=1;
  for(let i=0;i<points.length;i+=3)range=Math.max(range,Math.abs(points[i]),Math.abs(points[i+1]));
  const scale=245/range;
  ctx.strokeStyle='#456074';ctx.lineWidth=1;ctx.beginPath();
  ctx.moveTo(480,0);ctx.lineTo(480,540);ctx.moveTo(0,270);ctx.lineTo(960,270);ctx.stroke();
  for(let i=0;i<points.length;i+=3){
    ctx.fillStyle='hsl('+Math.max(10,Math.min(230,175-50*points[i+2]))+' 78% 64%)';
    ctx.fillRect(480+points[i]*scale,270-points[i+1]*scale,3,3);
  }
  ctx.fillStyle='#bed1dc';ctx.font='18px monospace';
  ctx.fillText('+X →   +Y ↑    ±'+range.toFixed(1)+' m',18,30);
}
function clearMap(reason){
  displayed=null;
  $('map').hidden=$('legend').hidden=true;
  overlay('mapWait',reason);
  note('mapNote','相对舱底高度 · 深色区没有占据高度记录');
}
function update(s){
  last=s;
  const {joints,yolo,mask}=s.rates||{};
  note('jRate',joints??'—');note('yRate',yolo??'—');note('lRate',mask??'—');
  note('jHint',s.degrees?'六轴关节反馈':'等待 /joint_states',s.degrees?'good':'warn');
  for(let i=0;i<6;i++)note('j'+(i+1),s.degrees?s.degrees[i].toFixed(1)+'°':'—');
  note('yHint',s.yolo?'检测到 '+s.yolo.boxes.length+' 个目标':'等待检测消息');
  if($('source').value==='boxes')drawBoxes(s.yolo);
  const jointGap=s.mask?.includes('JOINT_GAP');
  note('lHint',jointGap?'JOINT_GAP · 缺少匹配的关节反馈':s.mask||'等待过滤状态',
       s.mask==='FILTERED'?'good':s.mask?'warn':'');
  const m=s.occ;
  note('rev',m?.map_revision!=null?'R'+m.map_revision:'—');
  const state=m?.state||'等待状态';
  note('state',state,state==='VALID'?'good':'warn');
  note('mHint',m?.age!=null?'距末次融合 '+m.age+' s':m?'尚未融合':'等待地图消息',m?.age>2?'warn':'');
  note('receipt',s.receipt?.status||'等待回执',s.receipt?.status==='INTEGRATED'?'good':'warn');
  note('integrated',m?.integrated??'—');note('reject',m?.queue_rejected??'—');
  note('queue',s.receipt?s.receipt.queue+' ms':'—');note('fusion',s.receipt?s.receipt.fusion+' ms':'—');
  if(displayed && (!m || m.epoch!==displayed.epoch || (m.state && m.state!=='VALID'))){
    clearMap('地图状态已变化，请重新读取');
  }
}
async function poll(){
  if(paused||document.hidden)return;
  try{
    const r=await fetch('/status',{cache:'no-store', signal:AbortSignal.timeout(2500)});
    if(!r.ok)throw Error();
    const s=await r.json();
    if(paused)return;
    note('link','网页已连接','good');note('domain','ROS '+s.domain);
    update(s);
    note('updated','状态更新于 '+clock());
  }catch{
    note('link','连接中断','warn');update({});
  }
}
async function loop(){
  await poll();
  setTimeout(loop,1000);
}
$('pause').onclick=()=>{
  paused=!paused;
  $('pause').textContent=paused?'继续刷新':'暂停刷新';
  if(paused)note('link','状态已暂停','warn');
};
function controls(){
  $('source').disabled=$('surface').disabled=reading;
  $('grab').disabled=reading||$('source').value==='boxes';
}
$('source').onchange=()=>{
  controls();
  $('photo').hidden=true;
  ctx.clearRect(0,0,960,540);
  const boxes=$('source').value==='boxes';
  if(boxes)drawBoxes(last.yolo);else overlay('wait','点击「取一帧」读取当前画面');
  note('caption',boxes?'只接收框坐标，不传输原图':'单帧预览 · 取样后自动取消订阅');
};
function replaceImage(id,blob){
  const img=$(id);
  if(img.src)URL.revokeObjectURL(img.src);
  img.src=URL.createObjectURL(blob);img.hidden=false;
}
async function read(key){
  if(reading)return;
  reading=true;controls();
  const map=key==='surface', button=map?'surface':'grab';
  const title=$(button).textContent;
  $(button).textContent='读取中…';
  if(map)clearMap('读取高程…');
  else{
    $('photo').hidden=true;ctx.clearRect(0,0,960,540);overlay('wait','等待下一帧…');
    note('caption','取样中');
  }
  try{
    const r=await fetch('/preview/'+key,{method:'POST',signal:AbortSignal.timeout(12000)});
    if(!r.ok)throw Error((await r.json()).error);
    if(map){
      const h=name=>r.headers.get('X-'+name);
      displayed={epoch:Number(h('Epoch'))};
      replaceImage('map',await r.blob());
      overlay('mapWait','');$('legend').hidden=false;note('high',h('Height')+' m');
      const stale=h('Stale')==='1';
      note('mapNote',(stale?'过期 · 仅预览 · ':'')+'R'+h('Revision')+' · 读取时滞后 '+h('Age')+' s · '+clock(),stale?'warn':'');
    }else{
      let description='单帧快照';
      if(key==='lidar'||key==='filtered'){
        const points=new Float32Array(await r.arrayBuffer());
        plot(points);description='XY 俯视 · '+points.length/3+' 点 · 颜色表示 Z 高度';
      }else{
        replaceImage('photo',await r.blob());
        if(key==='depth')description='深度 0 – 4 m';
      }
      overlay('wait','');note('caption',description+' · '+clock());
    }
  }catch(error){
    if(map)clearMap(error.message);
    else{overlay('wait',error.message);note('caption','未采集画面','warn')}
  }finally{
    $(button).textContent=title;reading=false;controls();
  }
}
$('grab').onclick=()=>read($('source').value);
$('surface').onclick=()=>read('surface');
loop();
}
