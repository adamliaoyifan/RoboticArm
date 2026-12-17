import assert from 'node:assert/strict';
import {cellAt} from '../../../deployment_ws/scripts/orin_web_lite/study_grid.js';
const grid={width:3,height:5,origin:[-1,.17],resolution:.01};
let count=0;
for(const zoom of [.5,1,2])for(const dpr of [1,2]){
  const step=20*zoom*dpr;
  const left=57*dpr,top=38*dpr;
  const rect={left:left/dpr,top:top/dpr,width:3*step/dpr,height:5*step/dpr};
  const pick=(u,v)=>cellAt(rect,grid,(left+u*step)/dpr,(top+(5-v)*step)/dpr);
  for(let y=0;y<5;y++)for(let x=0;x<3;x++){
    const hit=pick(x+.5,y+.5);
    assert.deepEqual([hit.x,hit.y],[x,y]);
    assert.deepEqual(hit.xy,[-1+(x+.5)*.01,.17+(y+.5)*.01]);
    count++;
  }
  assert.deepEqual(pick(0,0).xy,grid.origin);
  for(const [x,y] of [[3,1],[1,5],[-.1,3],[2,-.1],[3.1,4],[1,5.1]]){
    assert.equal(pick(x,y),null);
  }
}
console.log(JSON.stringify({grid:'3x5',centers:count,excluded:36}));
