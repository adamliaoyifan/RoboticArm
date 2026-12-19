// Synthetic backend, real placement controller and canvas callbacks. No browser or ROS.
import assert from 'node:assert/strict';
import {attach} from './placement.js';

function element() {
  return {
    dataset:{}, children:[], append(...nodes){this.children.push(...nodes)},
    setAttribute(key,value){this[key]=value},
    replaceChildren(...nodes){this.children=nodes},
    querySelector(){return null}
  };
}
globalThis.document={createElement:element};
globalThis.Path2D=class {lineTo(){} closePath(){}};

const controls={}, events={};
const panel={querySelector:id=>controls[id]??=element()};
let lines=0;
const context=new Proxy({
  stroke(){if(this.strokeStyle==='#66ffd6')lines++},
  isPointInPath(){return true}
},{get:(target,key)=>target[key]??(()=>{})});
const canvas={
  width:500,height:500,getContext:()=>context,
  getBoundingClientRect:()=>({left:0,top:0,width:500,height:500}),
  addEventListener(type,listener){events[type]=listener}
};
const draw=()=>{
  lines=0;
  canvas.drawPlacements((_,[x,y])=>[x,y]);
};
const ui=attach(panel,canvas,draw);
const tick=()=>new Promise(resolve=>setImmediate(resolve));
const click=i=>controls['#choices'].children[i].onclick();
const point={clientX:100,clientY:100,button:0};
const items=[0,180].map((heading,i)=>({
  id:String(i),rank:i+1,pose_id:'WDH',heading,center:[0,0,0],
  corners:Array(8).fill([0,0,0]),coverage:1
}));
const identity={session_id:'fixture',version:3,catalog_id:'test'};
const page={...identity,items,total:items.length,pose_id:'ALL',offset:0};
const path=['align','pick_contact','pick_lift','carry','place_release','place_retreat']
  .map(name=>({name,points:[[0,0,0],[1,1,1]]}));
let answer=async ref=>({...identity,...ref,state:'VERIFIED',path});
const backend=(op,ref)=>op==='catalog'?page:answer(ref);

try {
  ui.open(backend);
  await tick();
  await click(0);
  assert.equal(lines,6);
  events.pointerdown(point);
  events.pointerup(point);
  assert.equal(lines,0,'3D overlap must remove the old path before returning to the event loop');
  assert.equal(controls['#choices'].children[0].className,'group');
  controls['#expand-choices'].onclick();

  await click(0);
  assert.equal(lines,6);
  let finish;
  answer=ref=>new Promise(resolve=>{
    finish=()=>resolve({...identity,...ref,state:'VERIFIED',path});
  });
  const pending=click(1);
  await tick();
  assert.equal(lines,0);
  ui.setConnected(false);
  finish();
  await pending;
  assert.equal(lines,0,'a late success must not redraw after stream loss');
  ui.setConnected(true);
  draw();
  assert.equal(lines,0);

  answer=async ref=>({...identity,...ref,state:'VERIFIED',path});
  await click(0);
  assert.equal(lines,6);
  ui.setConnected(false);
  assert.equal(lines,0,'disconnect must remove a previously verified path');
  ui.setConnected(true);
  await click(1);
  assert.equal(lines,6);
  answer=async ref=>({...identity,...ref,state:'FAILED',diagnostic:'COLLISION'});
  await click(0);
  assert.equal(lines,0);
  assert.equal(controls['#selection'].dataset.state,'FAILED');
  answer=async ref=>({...identity,...ref,state:'VERIFIED',path:path.slice(1)});
  await click(1);
  assert.equal(lines,0);
  assert.equal(controls['#selection'].dataset.state,'FAILED');
  assert.equal(controls['#choices'].children.length,0);
  console.log('Placement selection, stream loss, late success, failed and incomplete paths passed');
} finally {
  ui.reset();
}
