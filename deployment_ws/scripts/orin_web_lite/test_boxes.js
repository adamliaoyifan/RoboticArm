'use strict';
const assert=require('node:assert/strict'),vm=require('node:vm'),fs=require('node:fs');
const elements={},get=id=>elements[id]??={checked:false};
const strokes=[],labels=[];
let path,dash=[];
const ctx={
  canvas:{},createImageData:(w,h)=>({data:new Uint8Array(w*h*4)}),
  putImageData(){},drawImage(){},fillRect(){},save(){},restore(){},
  setLineDash(values){dash=Array.from(values)},
  beginPath(){path=[]},moveTo(x,y){path.push([x,y])},lineTo(x,y){path.push([x,y])},
  arc(x,y,r){path.push([x,y,r])},
  stroke(){strokes.push({color:this.strokeStyle,dash,path})},
  fillText(label,x,y){labels.push([label,this.fillStyle,x,y])}
};
const canvas={width:960,height:540,getContext:()=>ctx};
const renderer=vm.runInNewContext(fs.readFileSync(__dirname+'/render.js','utf8')+'\nrenderer',{
  document:{createElement:()=>canvas},$:get,redraw(){}
});
const draw=renderer(canvas,{parts:[],origin:[0,0,0],floorY:0},new Float32Array());
const identity=[1,0,0,0,0,1,0,0,0,0,1,0];
const state={matrices:{world:identity,elfin_base_link:identity}};
get('top').onclick();
draw(state);
assert.deepEqual(labels.map(l=>l[0]),['X','Y','Z']);
labels.length=0;
const target=[-.8,0,1];
function corners(x){
  return Array.from({length:8},(_,i)=>[x+(i&1)*.2,(i&2)*.1,(i&4)*.05]);
}
draw(state,null,null,{target,pick:[-.8,0,1.1],settled:target,
  sourceCorners:corners(-.8),boundCorners:corners(-.9),destinationCorners:corners(.2)});
for(const [color,x,dashed] of [['#56dfff',480,false],['#ffc068',456.5,true],['#69ef9e',715,false]]){
  const edges=strokes.filter(s=>s.color===color&&s.path[0].length===2);
  assert.equal(edges.every(s=>!!s.dash.length===dashed),true);
  const points=edges.flatMap(s=>s.path);
  assert.equal(points.length,24);
  assert.equal(Math.min(...points.map(p=>p[0])),x);
}
const markers=labels.filter(l=>l[0].length===2);
assert.deepEqual(Object.fromEntries(markers.map(([label,color])=>[label,color])),
  {'箱心':'#56dfff','抓取':'#ff91ca','落稳':'#69ef9e'});
const radii=new Set();
for(const marker of markers){
  const ring=strokes.find(s=>s.color===marker[1]&&s.path[0].length===3);
  assert.deepEqual(ring.path[0].slice(0,2),[480,270]);
  radii.add(ring.path[0][2]);
  for(const other of markers)if(marker!==other)
    assert.ok(Math.abs(marker[2]-other[2])>=48||Math.abs(marker[3]-other[3])>=24);
}
assert.equal(radii.size,3);
console.log('Legacy draw, three world boxes and coincident markers passed');
