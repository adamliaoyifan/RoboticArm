import assert from 'node:assert/strict';
import {pointerInCanvas} from '../../../deployment_ws/scripts/orin_web_lite/placement_layer.js';
for(const scale of [.5,1,2]) for(const dpr of [1,2]) for(const [width,height] of [[720,550],[1400,490]]) {
  const canvas={width:1200*dpr,height:700*dpr,getBoundingClientRect:()=>({width:width*scale,height:height*scale,left:32,top:25})};
  for(const [x,y] of [[0,0],[.2,.3],[.5,.5],[1,1]]) {
    const ratio=Math.min(width/1200,height/700);
    const clientX=32+(width/2+(x-.5)*1200*ratio)*scale;
    const clientY=25+(height/2+(y-.5)*700*ratio)*scale;
    const point=pointerInCanvas(canvas,{clientX,clientY});
    assert.ok(Math.abs(point[0]-x*canvas.width)<1e-8 && Math.abs(point[1]-y*canvas.height)<1e-8);
  }
}
