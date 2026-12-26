const get=id=>document.getElementById(id);
const box=get('box'), world=get('world'), ghost=get('ghost'), position=get('position');
let request,current,view,shifted=false;
const text=(id,value)=>get(id).textContent=value;
const value=n=>n.toLocaleString('zh-CN',{maximumFractionDigits:2});
const percent=(n,all)=>(n/all*100).toFixed(2)+'%';
const signed=n=>(n>0?'+':'')+value(n);
const pressed=(button,on)=>button.setAttribute('aria-pressed',String(on));
const areaLabel=area=>value(area/100)+' cm²';
const direction=p=>p.pose+' '+p.yaw+'°';
function draw(){
  drawReview(world,current,view,ghost.checked,shifted);
  drawBottom(get('footprint'),current,true);
  if(!current.rects)drawEntryPlan(current);
}
function setView(name){
  view=makeCamera(current,name);
  if(name!=='top')view.azimuth=-2.2;
  for(const button of get('views').children)pressed(button,button.dataset.view===name);
  draw();
}
function showOffset(on){
  shifted=on;
  const {offset,gap}=current;
  pressed(get('center'),!on);
  pressed(get('offset'),on);
  get('offset').disabled=!offset?.shift;
  const shift=offset?.shift;
  text('offset',shift?'取件前 · W '+signed(shift[0])+' / D '+signed(shift[1])+' mm':'无偏置样本');
  const reach=on?offset.gap:gap;
  const length=reach>0?'<b>释放点超界 '+value(reach)+' mm</b>':'释放点未超几何界，余量 '+value(-reach)+' mm';
  const result=on?(offset.ik==='release_only'?'仅释放姿态有逆解，未验轨迹。':'未找到释放逆解。'):
      offset && !shift?'网格内未找到未超界点。':'当前吸附点固定。';
  get('reach').innerHTML=length+'。'+result;
  if(on)text('reason','仅比较取件前假设。箱底位置不变，已持箱不能改吸附点。');
  else text('reason',shift?.some(Boolean)?'切换取件前假设可比较偏置。已持箱须换位置或朝向。':
                    '现场缺少标定、独立观测与载荷证据。未验证工具、撤离和轨迹。');
}
function showAreas(p){
  const totals=areas(p),all=p.extent[0]*p.extent[1];
  const legend=key=>'<span><i style="--color:'+colors[key]+'"></i>'+names[key]+'</span>';
  get('legend').innerHTML=Object.keys(totals).map(legend).join('');
  get('areas').innerHTML=Object.entries(totals).map(([key,n])=>
    '<div>'+legend(key)+'<b>'+areaLabel(n)+'</b></div>').join('');
  const metrics=p.rects?
    [['接触占比',percent(p.guaranteed,all)],['箱缝',p.seam+' mm'],['支撑判定',p.guard?'缺证':'通过']]:
    [['同高占比',percent(totals.contact,all)],['20 mm 范围',percent(totals.contact+totals.band,all)],['保证接触','缺证']];
  get('metrics').innerHTML=metrics.map(([k,v])=>'<div>'+k+'<b>'+v+'</b></div>').join('');
  text('area',areaLabel(all));
}
function show(p){
  current=p;
  shifted=false;
  const field=!p.rects;
  get('field').hidden=!field;
  get('attachment').hidden=!field;
  get('locator').hidden=!field;
  get('views').lastElementChild.hidden=!field;
  position.hidden=!field;
  showAreas(p);
  const sample=field?(p.entry?'entry':p.labels.includes('all')?'deep':null):p.guard?'guard':'proved';
  for(const b of get('examples').children)pressed(b,b.dataset.case===sample);
  text('positionTitle',direction(p)+' · '+(['WDH','DWH'].includes(p.pose)?'直立':'侧放'));
  text('location',(field?'中心距入口 '+value(p.inward)+' mm　':'受控对照　')+'箱底高度 '+value(p.bottom)+' mm');
  if(field){
    text('status','R1948 · 全部拒绝');
    text('support','20 mm 范围含同高格，只用于拟合候选平面。同高不代表能承重，保证接触要求 ≥ 60%。');
    text('footnote','灰蓝点为实测占用，黄线标入口。箱底按 10 mm 格裁剪。现场未生成执行轨迹。');
    text('trace',request.grid+' · '+p.id+' · '+p.key+'\n原始拒绝 '+p.first+' · 枚举 '+request.windows+
      ' · 关联层 '+p.layers+' · 箱体 '+p.body+' · 释放 '+p.release+'\n地图 '+data.source+'\n模型 '+data.model+
      '\n场景 '+data.scene+'\n偏置记录 '+(p.offset?.name || '未绑定')+
      '\n候选覆盖 '+Object.entries(p.areas).map(([mm,n])=>mm+' mm '+areaLabel(n*1e6)).join(' · '));
    showOffset(false);
  }else{
    text('status',p.guard?'双箱 · 支撑缺证':'双箱 · 受控通过');
    text('support','两个下箱各承担一块接触面。'+(p.guard?'箱缝处一格高度未知，不能确认整块箱底安全。':'两侧合计 '+areaLabel(p.guaranteed)+' 保证接触，超过 60% 门槛。'));
    text('reason',p.guard?'箱缝内紧贴箱底的一格未知。即使接触面积相同，仍须拒绝。':'受控场景已验证支撑、完整轨迹和释放。该记录不代表现场结果。');
    text('footnote','受控对照 · 下箱按接触范围示意，20 mm 栅格。与 R1948 现场地图分开。');
    text('trace','受控地图 '+p.sources[p.guard?1:0]+(p.guard?'':'\n轨迹 '+p.route));
  }
  setView(!field && view?.preset==='full'?'close':view?.preset || 'close');
}
function selectRequest(index,label){
  request=data.cases[box.value].requests[index];
  for(const button of get('directions').children)pressed(button,Number(button.value)===index);
  position.replaceChildren();
  for(const [i,p] of request.rows.entries()){
    const region=p.entry?'入口':p.labels.includes('all')?'深处':'入口范围外';
    const source=p.labels.includes('legacy')?'原候选':p.labels.includes('near20')?'邻近点':'复核点';
    position.add(new Option(region+' · '+source+'　'+value(p.inward)+' mm',i));
  }
  position.selectedIndex=Math.max(0,request.rows.findIndex(p=>p.labels.includes(label)));
  show(request.rows[position.value]);
}
for(const [i,item] of data.cases.entries()){
  box.add(new Option(item.name+'　'+item.size.join(' × ')+' mm',i));
}
for(const [i,r] of data.cases[0].requests.entries()){
  const button=document.createElement('button');
  button.value=i;
  button.innerHTML=r.pose==='auto'?'自动摘要':'<span>'+(i<4?'直立':'侧放')+'</span>'+direction(r);
  button.onclick=()=>selectRequest(i,current.labels?.includes('all')?'all':undefined);
  get('directions').append(button);
}
for(const b of get('examples').children)b.onclick=()=>{
  const key=b.dataset.case;
  if(key==='guard'||key==='proved')show({...data.control,guard:key==='guard'});
  else{box.value=0;selectRequest(key==='entry'?0:6,key==='entry'?'entry':'all')}
};
position.onchange=()=>show(request.rows[position.value]);
box.onchange=()=>selectRequest(data.cases[0].requests.findIndex(r=>r.pose===request.pose&&r.yaw===request.yaw));
get('center').onclick=()=>{showOffset(false);draw()};
get('offset').onclick=()=>{showOffset(true);draw()};
for(const b of get('views').children)b.onclick=()=>setView(b.dataset.view);
get('locator').onclick=()=>setView('full');
get('reset').onclick=()=>setView('close');
ghost.onchange=draw;
function zoom(factor){view.zoom=Math.max(.5,Math.min(4,view.zoom*factor));draw()}
get('plus').onclick=()=>zoom(1.2);
get('minus').onclick=()=>zoom(1/1.2);
world.onwheel=e=>{e.preventDefault();zoom(e.deltaY<0?1.1:1/1.1)};
world.onpointerdown=e=>world.setPointerCapture(e.pointerId);
world.onpointermove=e=>{
  if(!world.hasPointerCapture(e.pointerId))return;
  view.azimuth-=e.movementX*.01;
  view.tilt=Math.max(.15,Math.min(Math.PI/2,view.tilt+e.movementY*.01));
  draw();
};
window.addEventListener('resize',draw);
selectRequest(0);
