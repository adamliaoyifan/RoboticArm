'use strict';
const $=id=>document.getElementById(id);
const studyWorld=globalThis.location?.pathname==='/world';
const inactive=()=>document.hidden||(studyWorld&&window.frameElement?.parentElement.hidden);
let plan,liveBox,boxBusy=false,liveFrame,visibilityEpoch=0,placement;
if(studyWorld){
  document.body.classList.add('study-world');
  if (window.parent.bindPlacement) {
    const css=document.createElement('link');
    css.rel='stylesheet';css.href='/placement.css';document.head.append(css);
    $('workbench').removeAttribute('style');
    import('./placement.js').then(({attach}) => {
      placement=attach($('placements'),$('world'),redraw);
      window.parent.bindPlacement(placement);
    }).catch(()=>label('connection','候选面板加载失败',true));
  }
  $('box-title').textContent='实测箱 · 紫色虚线';
}
let draw,meta,state,grid,points,queued=false,paused=false,busy=false;
let key='',stamp='',jointStamp='',lastSample=0,counts=[0,0,0,0];
function label(id,text,warn=false){
  $(id).textContent=text;$(id).classList.toggle('warn',warn);
}
function redraw(){
  if(queued||!draw||(studyWorld&&inactive()))return;
  queued=true;
  requestAnimationFrame(()=>{
    queued=false;
    if(studyWorld&&inactive())return;
    draw(state,grid,points,plan,liveBox);
    if(studyWorld&&liveFrame)window.dispatchEvent(new CustomEvent('live-drawn',{detail:liveFrame}));
    counts[0]++;
  });
}
function showBoxes({yolo,measured,review,liveBox:box}){
  const sizes=(yolo?.boxes||[]).map(({rect:[x,y,r,b],held},i)=>
    '#'+(i+1)+' '+(r-x)+'×'+(b-y)+' px'+(held?' (保持)':''));
  label('pixels','YOLO　'+(sizes.join('　')||'—'));
  const mm=(values,separator)=>values?.map(v=>v==null?'—':(v*1000).toFixed(1)).join(separator)||'—';
  label('liveSize',mm(measured,' × '));
  liveBox=box??null;
  label('liveCenter',mm(liveBox?.center,' / '));
  plan=review.plan;
  label('review',[review.status,review.run].filter(Boolean).join(' · '),!plan);
  for(const id of ['measured','bound'])$(id).textContent=mm(plan?.[id],' × ');
  for(const id of ['target','pick','settled'])$(id).textContent=mm(plan?.[id],' / ');
}
function showDetection(detection){
  const {measured,liveBox,reason,stamp,instance,generation,ageMs}=detection;
  showBoxes({measured,liveBox,review:{status:reason}});
  label('pixels',stamp?instance+' · 代次 '+generation+' · '+stamp+' ns · '+ageMs+' ms':'—');
}
async function refreshBoxes(){
  if(studyWorld)return;
  if(boxBusy||paused||document.hidden)return;
  boxBusy=true;
  try{
    const res=await fetch('/live/boxes',{cache:'no-store',signal:AbortSignal.timeout(1500)});
    if(!res.ok)throw Error('HTTP '+res.status);
    const data=await res.json();
    if(!paused&&!document.hidden)showBoxes(data);
  }catch(error){
    if(!paused)showBoxes({review:{status:'箱体数据不可用'}});
  }finally{boxBusy=false;redraw()}
}
function reset(message){
  liveFrame=null;
  if(studyWorld)showDetection({reason:'等待当前检测'});
  else showBoxes({review:{status:'等待箱体数据'}});
  key=stamp=jointStamp='';grid=points=null;state=meta.reference;
  label('connection',message,true);
  label('pose',studyWorld?'无实时关节':'静态参考',true);label('cloud','—');label('map','—');redraw();
}
// Display-only max Z of the sampled returns in each 5 cm square.
// Unobserved squares stay transparent. This grid never enters planning or OCC.
function scanHeight(data){
  const [x0,y0,z0]=meta.origin,step=meta.resolution;
  const [ny,nx]=meta.shape,block=Math.max(1,Math.round(.05/step));
  const result=new Uint16Array(nx*ny);
  for(let i=0;i<data.length;i+=3){
    const x=Math.floor((data[i]-x0)/step),y=Math.floor((data[i+1]-y0)/step),h=data[i+2]-z0;
    if(x<0||y<0||x>=nx||y>=ny||h<0||h>meta.height)continue;
    const centerX=Math.min(nx-1,x-x%block+Math.floor(block/2));
    const centerY=Math.min(ny-1,y-y%block+Math.floor(block/2));
    const k=centerY*nx+centerX;
    result[k]=Math.max(result[k],1+Math.round(h*1000));
  }
  return result;
}
async function refresh(){
  if(busy||paused||inactive()||!draw)return;
  const epoch=visibilityEpoch;
  busy=true;
  const mode=$('mode').value, visible=$('height').checked;
  const scan=mode==='scan'&&visible, archived=mode==='prescan'&&visible;
  const query=new URLSearchParams({cloud:+($('points').checked||scan),height:+(visible&&mode==='occ'),key});
  try{
    const res=await fetch('/live/frame?'+query,{cache:'no-store',signal:AbortSignal.timeout(studyWorld?250:1500)});
    if(!res.ok)throw Error('HTTP '+res.status);
    const buffer=await res.arrayBuffer();
    if(paused||inactive()||epoch!==visibilityEpoch||mode!==$('mode').value||visible!==$('height').checked)return;
    const end=4+new DataView(buffer).getUint32(0,true);
    const s=JSON.parse(new TextDecoder().decode(new Uint8Array(buffer,4,end-4)));
    state=s.pose||meta.reference;
    if(s.pose?.stamp && jointStamp!==s.pose.stamp)counts[1]++;
    jointStamp=s.pose?.stamp||'';
    if(!s.key){key='';grid=null}
    if(s.bytes){
      grid=new Uint16Array(buffer.slice(end,end+s.bytes));
      if(grid.length!==meta.shape[0]*meta.shape[1])throw Error('高程尺寸不符');
      key=s.key;counts[2]++;
    }
    points=new Float32Array(buffer.slice(end+s.bytes));
    if(archived)grid=meta.prescan.grid;
    if(scan && s.stamp)grid=scanHeight(points);
    if(s.stamp&&stamp!==s.stamp){
      counts[3]++;
      if(scan)counts[2]++;
    }
    stamp=s.stamp;
    label('cloud',s.cloud,$('points').checked&&!stamp);
    if(studyWorld){
      showDetection(s.detection);
      liveFrame=s;
      placement?.setConnected(true);
      label('pose',s.pose?s.pose.stamp+' ns · '+s.pose.ageMs+' ms':s.reason,!s.pose);
    }else label('pose',s.pose?s.reason:'静态参考 · '+s.reason,!s.pose);
    const stale=s.age>2||s.age<0;
    const map=s.key?'R'+s.key.split('/')[1]+' · '+s.age+' s'+(stale?' · 时效异常':''):s.error||'等待高程';
    if(archived)label('map','静态预扫描 · E'+meta.prescan.epoch+'/R'+meta.prescan.revision);
    else if(scan)label('map',stamp?'单帧 5 cm · 含舱壁 · 非 OCC':'等待雷达扫描',!stamp);
    else label('map',$('height').checked?map:'已关闭',$('height').checked&&(!s.key||stale));
    if(studyWorld)label('connection','只读 · 不可执行 · '+(s.pose?s.reason:s.reason+' · 已隐藏机械臂'),!s.pose);
    else label('connection',s.pose?'现场反馈 · '+meta.config:'静态参考姿态 · 未获取有效关节反馈',!s.pose);
    redraw();
  }catch(error){
    if(!paused&&!inactive()&&epoch===visibilityEpoch){
      placement?.setConnected(false);
      reset('连接中断 · '+error.message);
    }
  }finally{busy=false}
}
function sample(){
  const now=performance.now(),dt=(now-lastSample)/1000;
  if(lastSample && !paused && !document.hidden){
    label('hz',counts.map((n,i)=>i===1&&!jointStamp?'—':(n/dt).toFixed(1)).join(' / ')+' Hz',counts[0]/dt<5);
  }
  lastSample=now;counts=[0,0,0,0];
}
$('pause').onclick=()=>{
  paused=!paused;
  $('pause').textContent=paused?'继续':'暂停';
  if(paused){
    label('connection','已暂停 · 画面冻结',true);label('hz','暂停');label('pose','暂停');
  }else{sample();refresh();refreshBoxes()}
};
$('mode').onchange=()=>{
  grid=null;key='';$('height').checked=true;lastSample=0;sample();redraw();refresh();
};
for(const id of ['arm','shell','height','points'])$(id).onchange=()=>{redraw();refresh()};
function visibility(){
  visibilityEpoch++;
  if(studyWorld&&draw)reset('重新连接…');
  if(!inactive()&&!paused&&draw){
    if(!studyWorld)reset('重新连接…');
    sample();refresh();refreshBoxes();
  }
}
if(studyWorld)window.addEventListener('study-visibility',visibility);
document.addEventListener('visibilitychange',visibility);
async function start(){
  const [info,mesh]=await Promise.all([fetch('/live/model'),fetch('/live/mesh')]);
  if(!info.ok||!mesh.ok)throw Error('模型加载失败');
  meta=await info.json();
  if(meta.prescan){
    const bytes=Uint8Array.from(atob(meta.prescan.grid),c=>c.charCodeAt(0));
    if(bytes.length!==2*meta.shape[0]*meta.shape[1])throw Error('预扫描尺寸不符');
    meta.prescan.grid=new Uint16Array(bytes.buffer);
    $('mode').add(new Option('静态预扫描 · R'+meta.prescan.revision,'prescan'));
    $('mode').value='prescan';
  }
  const raw=new Float32Array(await mesh.arrayBuffer());
  // Leave room below the pedestal for the floor pickup envelope.
  draw=renderer($('world'),meta,raw,180);
  $('scale').textContent=meta.height.toFixed(3)+' m';
  reset('等待反馈');sample();refresh();
  // Fixed cadence with at most one outstanding request. Drop missed ticks.
  if(!studyWorld){refreshBoxes();setInterval(refreshBoxes,500)}
  // Leave room for the next paint before the next 10 Hz joint stamp.
  setInterval(refresh,studyWorld?60:80);
  setInterval(sample,3000);
}
function connect(){
  start().catch(error=>{
    label('connection',error.message,true);
    if(studyWorld)setTimeout(connect,1000);
  });
}
connect();
