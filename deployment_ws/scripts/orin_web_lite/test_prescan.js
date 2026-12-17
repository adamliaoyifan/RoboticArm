// Exercise the selector without a browser, live graph or HTTP listener.
const assert=require('node:assert/strict'),vm=require('node:vm'),fs=require('node:fs');
const liveBox={center:[-.8,.2,1.12],corners:Array.from({length:8},(_,i)=>{
  const x=(i&1) ? .2 : -.2,y=(i&2) ? .1 : -.1;
  return [-.8+x-y,.2+x+y,i&4?1.32:.92];
})};
let activePlan,activeLive,boxes={liveBox,yolo:{boxes:[{rect:[10,20,310,240]}]},measured:[.5,.3,null],
  review:{status:'规划快照',plan:{target:[1,2,.4],pick:[1,2,.6],settled:[-1,0,.4],measured:[.5,.3,.4],bound:[.6,.4,.45]}}};
const elements={}, frames=[], tick=()=>new Promise(resolve=>setImmediate(resolve));
const get=id=>elements[id]??={checked:true,classList:{toggle(){}},add(){}};
const model={shape:[1,2],height:2,prescan:{epoch:1,revision:42,grid:'ZQAAAA=='}};
async function fetch(url){
  if(url==='/live/boxes')return {ok:true,json:async()=>boxes};
  if(url==='/live/model')return {ok:true,json:async()=>model};
  if(url==='/live/mesh')return {ok:true,arrayBuffer:async()=>new ArrayBuffer(0)};
  const occ=new URLSearchParams(url.split('?')[1]).get('height')==='1';
  const header=Buffer.from(JSON.stringify({key:occ?'2/50':'',age:.2,bytes:occ?4:0}));
  const bytes=new Uint8Array(4+header.length+(occ?4:0));
  new DataView(bytes.buffer).setUint32(0,header.length,true);
  bytes.set(header,4);
  if(occ)bytes.set([0,0,201,0],4+header.length);
  return {ok:true,arrayBuffer:async()=>bytes.buffer};
}
vm.runInNewContext(fs.readFileSync(__dirname+'/world.js','utf8'),{
  document:{getElementById:get,addEventListener(){}},Option:class{},fetch,
  renderer:()=>((state,grid,points,plan,live)=>{activeLive=live;activePlan=plan;if(grid)frames.push(Array.from(grid))}),
  setInterval(){},requestAnimationFrame:fn=>fn(),performance,atob,AbortSignal,URLSearchParams,TextDecoder
});
(async()=>{
  await tick();
  assert.match(get('map').textContent,/静态预扫描.*R42/);
  assert.deepEqual(frames.at(-1),[101,0]);
  assert.match(get('pixels').textContent,/300×220 px/);
  assert.equal(get('liveSize').textContent,'500.0 × 300.0 × —');
  assert.equal(get('bound').textContent,'600.0 × 400.0 × 450.0');
  assert.equal(get('pick').textContent,'1000.0 / 2000.0 / 600.0');
  assert.equal(activePlan,boxes.review.plan);
  assert.equal(activeLive,liveBox);
  boxes={liveBox,review:{status:'复核已停止'}};
  get('pause').onclick();get('pause').onclick();await tick();
  assert.equal(activePlan,undefined);
  assert.equal(get('settled').textContent,'—');
  assert.equal(activeLive,liveBox);
  assert.equal(get('liveCenter').textContent,'-800.0 / 200.0 / 1120.0');
  boxes.liveBox=null;
  get('pause').onclick();get('pause').onclick();await tick();
  assert.equal(activeLive,null);
  assert.equal(get('liveCenter').textContent,'—');
  get('mode').value='occ';get('mode').onchange();await tick();
  assert.match(get('map').textContent,/R50/);
  assert.deepEqual(frames.at(-1),[0,201]);
  get('mode').value='prescan';get('mode').onchange();await tick();
  assert.deepEqual(frames.at(-1),[101,0]);
  console.log('static R42 -> live R50 -> static R42 passed');
})();

// Exercise the real renderer with a recording canvas, including review's four-argument call.
{
  const paths=[],labels=[];
  let edges;
  const ctx={
    createImageData:(w,h)=>({data:new Uint8Array(w*h*4)}),
    beginPath(){edges=0},moveTo(){},lineTo(){edges++},
    stroke(){if(edges===12)paths.push(this.strokeStyle)},
    fillText(text){labels.push(text)},fillRect(){},drawImage(){},
    save(){},restore(){},arc(){},setLineDash(){}
  };
  const canvas={width:320,height:240,getContext:()=>ctx};
  const env={$:()=>({}),document:{createElement:()=>({getContext:()=>({canvas:{},putImageData(){}})})}};
  vm.runInNewContext(fs.readFileSync(__dirname+'/render.js','utf8'),env);
  const draw=env.renderer(canvas,{parts:[],origin:[0,0,0],floorY:0});
  const identity=[1,0,0,0,0,1,0,0,0,0,1,0];
  const state={matrices:{world:identity,elfin_base_link:identity}};
  draw(state,null,null,undefined,liveBox);
  assert.equal(paths.length,1);
  assert.ok(labels.includes('实测'));
  labels.length=0;
  draw(state,null,null,{sourceCorners:liveBox.corners,target:liveBox.center});
  assert.equal(paths.length,2);
  assert.notEqual(paths[0],paths[1]);
  assert.ok(labels.includes('箱心')&&!labels.includes('实测'));
}
