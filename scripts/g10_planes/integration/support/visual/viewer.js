const get=id=>document.getElementById(id);
const world=get('world'),box=get('box'),views=get('views'),ghost=get('ghost');
const poseKeys=['WDH','DWH','WHD','HWD'];
const names=['直立','直立','侧放','侧放'];
let current,view,bottomBox,drag=null,queue=0;
const format=n=>n.toLocaleString('en-US',{maximumFractionDigits:3});
const area=mm=>format(mm/100)+' <small>cm²</small>';
const ratio=p=>(100*p.contact/(p.extent[0]*p.extent[1])).toFixed(2)+'%';
function render(){
  queue=0;
  drawScene(world,current,view,ghost.checked);
}
function schedule(){if(!queue)queue=requestAnimationFrame(render)}
function setView(which){
  view=makeCamera(current,which);
  for(const el of views.children)el.setAttribute('aria-pressed',String(el.dataset.view===which));
  render();
}
function drawCharts(){
  if(!get('comparison').hidden){drawComparisons();return}
  drawLocator(get('plan'),current);
  bottomBox=drawBottom(get('footprint'),current,true);
  for(const el of get('poses').children){
    drawBottom(el.querySelector('canvas'),data.cases[box.value].poses[el.dataset.pose]);
  }
}
function choose(key){
  const selected=data.cases[box.value];
  current=selected.poses[key];
  const [w,d,h]=current.extent,[x,y,z]=current.base;
  get('size').innerHTML=w+' × '+d+' <small>mm</small>';
  get('ratio').textContent=ratio(current);
  get('fill').style.width=ratio(current);
  get('gap').innerHTML='至少需要 '+area(.6*w*d)+'，还差 <b>'+area(.6*w*d-current.contact)+'</b>';
  get('total').innerHTML=area(w*d);
  for(const name of Object.keys(colors))get(name).innerHTML=area(current[name]);
  const i=poseKeys.indexOf(key);
  get('poseTitle').textContent=key+' '+names[i]+' · '+(i%2?'90° / 270°':'0° / 180°');
  get('location').textContent='底面中心 ('+format(x+w/2+data.origin[0])+', '+format(y+d/2+data.origin[1])+') mm　距舱底 '+format(z)+' mm';
  for(const el of get('poses').children){
    const p=selected.poses[el.dataset.pose];
    el.setAttribute('aria-pressed',String(p===current));
    el.querySelector('strong').textContent=ratio(p);
  }
  get('tip').hidden=true;
  drawCharts();
  if(get('comparison').hidden)setView(view?.preset||'close');
}
function zoomBy(factor){
  view.zoom=Math.max(.3,Math.min(4,view.zoom*factor));schedule();
}
function orbit(dx,dy){
  view.azimuth+=dx;view.tilt=Math.min(Math.PI/2,Math.max(.10,view.tilt+dy));schedule();
}
for(const [i,item] of data.cases.entries()){
  const label=item.name==='carryon'?'登机箱':item.name==='standard'?'标准箱':item.name==='large'?'大号箱':'随机箱';
  box.add(new Option(label+' '+item.name+'　'+item.size.join(' × ')+' mm',i));
}
for(const [i,key] of poseKeys.entries()){
  const b=document.createElement('button');
  b.dataset.pose=key;
  b.innerHTML='<canvas aria-hidden="true"></canvas><span><b>'+key+'</b><span>'+names[i]+' · '+(i%2?'90°':'0°')+'</span></span><strong></strong>';
  b.onclick=()=>choose(key);get('poses').append(b);
}
box.onchange=()=>choose(current.pose);
for(const b of views.children)b.onclick=()=>setView(b.dataset.view);
get('plus').onclick=()=>zoomBy(1.2);
get('minus').onclick=()=>zoomBy(1/1.2);
get('reset').onclick=()=>setView(view.preset);
get('locator').onclick=()=>setView(view.preset==='full'?'close':'full');
ghost.onchange=schedule;
world.addEventListener('wheel',e=>{e.preventDefault();zoomBy(Math.exp(-e.deltaY*.001))},{passive:false});
world.onpointerdown=e=>{
  world.setPointerCapture(e.pointerId);
  drag={id:e.pointerId,x:e.clientX,y:e.clientY};
};
world.onpointermove=e=>{
  if(drag?.id!==e.pointerId)return;
  orbit((e.clientX-drag.x)*.009,(e.clientY-drag.y)*.007);
  drag.x=e.clientX;drag.y=e.clientY;
};
world.onlostpointercapture=()=>{drag=null};
world.onkeydown=e=>{
  const step={ArrowRight:[.12,0],ArrowLeft:[-.12,0],ArrowUp:[0,.1],ArrowDown:[0,-.1]}[e.key];
  if(step){e.preventDefault();orbit(...step)}
};
const footprint=get('footprint'),tip=get('tip');
footprint.onpointerleave=()=>{tip.hidden=true};
footprint.onpointermove=e=>{
  const {left,up,k}=bottomBox,[w,d]=current.extent;
  const x=(e.offsetX-left)/k,y=d-(e.offsetY-up)/k;
  tip.hidden=x<0||y<0||x>=w||y>=d;
  if(tip.hidden)return;
  const [a,b,z]=current.base;
  const v=cellAt(x+a,y+b);
  tip.textContent=v===255?'该列缺少观测':v*pitch===z?'与箱底同高':'低于箱底 '+format(z-v*pitch)+' mm';
};
function drawComparisons(){
  const item=data.cases[box.value];
  for(const [i,tile] of [...get('comparison').children].entries()){
    const candidate=item.poses[poseKeys[i]];
    const [w,d]=candidate.extent;
    const cam=makeCamera(candidate,'close');
    cam.tile=true;
    tile.querySelector('strong').textContent=ratio(candidate);
    tile.querySelector('small').textContent='距舱底 '+candidate.base[2]+' mm';
    tile.querySelector('em').innerHTML=area(candidate.contact)+' / '+area(w*d);
    drawScene(tile.querySelector('.space'),candidate,cam,true);
    drawBottom(tile.querySelector('.patch'),candidate);
    drawLocator(tile.querySelector('.position'),candidate);
  }
}
function toggleComparison(key){
  const enabled=get('comparison').hidden;
  get('compare').setAttribute('aria-pressed',String(enabled));
  get('compare').textContent=enabled?'返回详情':'并排对比';
  get('detail').hidden=enabled;
  get('comparison').hidden=!enabled;
  if(enabled)drawComparisons();
  else{view=null;choose(key)}
}
for(const [i,key] of poseKeys.entries()){
  const tile=document.createElement('button');
  tile.className='tile';
  tile.innerHTML='<canvas class="space"></canvas><span class="tileTop"><b>'+key+'　'+names[i]+
    '</b><small></small><strong></strong></span><canvas class="position"></canvas>'+
    '<canvas class="patch"></canvas><span class="tileBottom">同高支撑 / 底面积 <em></em></span>';
  tile.onclick=()=>toggleComparison(key);
  get('comparison').append(tile);
}
get('compare').onclick=()=>toggleComparison(current.pose);
choose('HWD');
new ResizeObserver(()=>{drawCharts();if(get('comparison').hidden)schedule()}).observe(document.querySelector('main'));
