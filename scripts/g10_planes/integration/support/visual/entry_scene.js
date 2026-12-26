function drawCloud(ctx,cam,width,height){
  const [sx,sy]=[cam.c,cam.s].map(x=>x>0?1:-1);
  const radius=Math.max(.6,cam.scale*pitch*.64);
  const shades=Array.from({length:159},(_,z)=>'hsl(210,20%,'+(29+Math.min(z*.29,34))+'%)');
  let level=-1;
  for(const i of voxelOrder(sx,sy)){
    const z=occupied[i+2];
    const [x,y]=cam.point((occupied[i]+.5)*pitch,(occupied[i+1]+.5)*pitch,(z+.5)*pitch);
    if(x < -radius || y < -radius || x > width+radius || y > height+radius)continue;
    if(level!==z){level=z;ctx.fillStyle=shades[z]}
    ctx.fillRect(x-radius,y-radius,2*radius,2*radius);
  }
}
function drawPads(ctx,cam,p){
  const [x,y,z]=p.base, [w,d]=p.extent, mid=y+d/2;
  for(const [a,b] of [[y,mid-p.seam/2],[mid+p.seam/2,y+d]]){
    const walls=[[x,a],[x+w,a],[x+w,b],[x,b]];
    for(const [i,front] of [cam.s<0,cam.c>0,cam.s>0,cam.c<0].entries()){
      if(!front)continue;
      const corners=[walls[i],walls[(i+1)%4]];
      polygon(ctx,[...corners.map(q=>cam.point(...q,z)),...corners.reverse().map(q=>cam.point(...q,0))],
              i%2?'#375169':'#4b6980','#7596ac');
    }
  }
}
function arrow(ctx,from,to,color,text){
  const a=Math.atan2(to[1]-from[1],to[0]-from[0]);
  const wing=t=>[to[0]-8*Math.cos(a+t),to[1]-8*Math.sin(a+t)];
  ctx.save();
  ctx.shadowBlur=3;ctx.shadowColor='#061624';ctx.lineJoin='round';
  polygon(ctx,[from,to],null,color,2.5,false);
  polygon(ctx,[wing(.52),to,wing(-.52)],color,color);
  ctx.font='bold 14px sans-serif';ctx.textAlign='center';ctx.fillStyle=color;
  ctx.fillText(text,to[0],to[1]-10);
  ctx.restore();
}
function drawAttachment(ctx,cam,p,shifted){
  const [x,y,z]=p.base, [w,d,h]=p.extent, a=p.yaw*Math.PI/180;
  const side=p.pose==='WHD' || p.pose==='HWD';
  const anchor=[x+w/2,y+d/2,z+h/2];
  if(side){anchor[0]+=Math.sin(a)*w/2;anchor[1]-=Math.cos(a)*d/2}
  else anchor[2]+=h/2;
  const from=cam.point(...anchor);
  const delta=shifted && p.offset.delta;
  const to=delta?cam.point(...anchor.map((v,i)=>v+delta[i])):from;
  const axis=cam.vector(Math.cos(a),Math.sin(a),0);
  const k=1/Math.hypot(...axis);
  const along=n=>from.map((v,i)=>v+axis[i]*k*n);
  arrow(ctx,along(22),along(56),'#e8fcff','+W');
  const dot=(pos,r,color)=>{
    ctx.beginPath();ctx.arc(...pos,r,0,2*Math.PI);
    ctx.fillStyle=color;ctx.fill();ctx.strokeStyle='#022739';ctx.lineWidth=2;ctx.stroke();
  };
  dot(from,7,'white');
  if(delta && delta.some(Boolean)){
    arrow(ctx,from,to,'#ff8158','');
    dot(to,4,'#ff8158');
  }
  ctx.font='bold 13px sans-serif';ctx.textAlign='center';
  const label=shifted?'假设吸附点':'中心吸附点';
  const px=Math.max(45,Math.min(ctx.canvas.clientWidth-45,to[0]));
  ctx.fillStyle='#0a2136ec';ctx.fillRect(px-41,to[1]+11,82,23);
  ctx.fillStyle=shifted?'#ffbd9f':'#effbff';ctx.fillText(label,px,to[1]+27);
}
function drawEntryPlan(p){
  const canvas=get('plan');
  drawLocator(canvas,p);
  const ctx=canvas.getContext('2d'), w=canvas.clientWidth,h=canvas.clientHeight;
  const low=(D-(398-data.origin[1]))*h/D, high=(D-(-928-data.origin[1]))*h/D;
  ctx.fillStyle='#ffe478';ctx.fillRect(0,low,3,high-low);
  const middle=(low+high)/2;
  arrow(ctx,[1,middle],[15,middle],'#ffe478','');
  const [x,y]=p.base,[u,v]=p.extent;
  ctx.strokeStyle='#fff';ctx.lineWidth=1.5;
  ctx.strokeRect(x*w/W,(D-y-v)*h/D,u*w/W,v*h/D);
}
function drawReview(canvas,p,camera,ghost,shifted){
  const {ctx,width,height}=surface(canvas);
  const cam=project(camera,width,height,p);
  if(p.rects)drawPads(ctx,cam,p);
  else{
    frame(ctx,cam,camera.preset==='full');
    drawCloud(ctx,cam,width,height);
    if(camera.preset==='full'){
      const entry=cam.point(0,720,100);
      arrow(ctx,entry,cam.point(285,720,100),'#ffe478','入口');
    }
  }
  drawGhost(ctx,cam,p,ghost);
  if(ghost)drawAttachment(ctx,cam,p,shifted);
  if(p.guard){
    const [x,y]=p.guardXY;
    const pt=cam.point(x+10,y+10,p.base[2]);
    arrow(ctx,[pt[0]+48,pt[1]-43],pt,'#ffe678','未知格');
  }
}
