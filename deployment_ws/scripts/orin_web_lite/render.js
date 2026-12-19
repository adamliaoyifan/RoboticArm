'use strict';
// Orthographic projection and a local depth buffer work on Orin browsers without WebGL.
function renderer(canvas,meta,raw,homeZoom=217){
  const ctx=canvas.getContext('2d');
  const width=canvas.width, height=canvas.height;
  const frame=ctx.createImageData(width,height), rgba=new Uint32Array(frame.data.buffer);
  const depth=new Float32Array(width*height);
  const layer=document.createElement('canvas').getContext('2d');
  layer.canvas.width=width;layer.canvas.height=height;
  const palette={pedestal:[83,112,139],suction_panel:[255,169,60],camera_link:[43,68,89],
    mid360_mount_frame:[80,240,190],elfin_base:[91,152,199],elfin_link1:[69,156,222],
    elfin_link3:[69,156,222],elfin_link5:[69,156,222]};
  let offset=0;
  const parts=meta.parts.map(([name,size])=>{
    const local=raw.subarray(offset,offset+size);offset+=size;
    return {name,local,v:new Float32Array(size)};
  }).filter(part=>part.name!=='container_link');
  const heat=[[53,112,232],[33,212,204],[185,238,102],[255,103,74]];
  const colors=Uint32Array.from({length:256},(_,i)=>{
    const j=Math.min(2,Math.floor(i/85)),t=i/85-j;
    const [r,g,b]=heat[j].map((v,k)=>Math.round(v*(1-t)+heat[j+1][k]*t));
    return (255<<24)|(b<<16)|(g<<8)|r;
  });
  // Preserve the height hue while keeping the selected support visually distinct.
  const backdrop=colors.map(rgb=>0xff000000|((rgb&0xfefefe)>>>1));
  let yaw=.68,pitch=.39,zoom=homeZoom,center=[-.8,.2,1.12],pan=[0,0];
  const study=meta.study;
  function resetStudy(top){
    yaw=top?0:.45;pitch=top?Math.PI/2:.85;
    center=study.center;zoom=top?study.topZoom:homeZoom;pan=[0,0];
  }
  if(study)resetStudy(false);
  function triangle(v,i,color){
    const x=v[i],y=v[i+1],z=v[i+2],ax=v[i+3]-x,ay=v[i+4]-y,az=v[i+5]-z;
    const bx=v[i+6]-x,by=v[i+7]-y,bz=v[i+8]-z;
    const det=ax*by-ay*bx;
    if(Math.abs(det)<.04)return;
    const left=Math.max(0,Math.ceil(x+Math.min(0,ax,bx)));
    const right=Math.min(width-1,Math.floor(x+Math.max(0,ax,bx)));
    const top=Math.max(0,Math.ceil(y+Math.min(0,ay,by)));
    const bottom=Math.min(height-1,Math.floor(y+Math.max(0,ay,by)));
    const nx=ay*bz-az*by,ny=az*bx-ax*bz;
    const light=.52+.62*Math.max(0,(-.36*nx-.68*ny+.63*det)*Math.sign(det)/
      Math.sqrt(nx*nx+ny*ny+det*det));
    const rgb=0xff000000|Math.min(255,color[0]*light)|
      (Math.min(255,color[1]*light)<<8)|(Math.min(255,color[2]*light)<<16);
    for(let row=top;row<=bottom;row++){
      for(let col=left;col<=right;col++){
        const u=((col-x)*by-(row-y)*bx)/det;
        const w=((row-y)*ax-(col-x)*ay)/det;
        if(u<0||w<0||u+w>1)continue;
        const k=row*width+col,d=z+az*u+bz*w;
        if(d>depth[k]){depth[k]=d;rgba[k]=rgb}
      }
    }
  }
  // Box coordinates are world metres. Each corner index encodes x, y, z in bits 0..2.
  function drawBoxes(plan,liveBox,xy){
    const cyan='#56dfff',mint='#69ef9e',violet='#d7a0ff';
    ctx.save();
    for(const [corners,color,dash] of [
      [plan?.sourceCorners,cyan,[]],[plan?.destinationCorners,mint,[]],
      [plan?.boundCorners,'#ffc068',[7,5]],[liveBox?.corners,violet,[3,3]]
    ]){
      if(corners?.length!==8)continue;
      const vertices=corners.map(point=>xy('world',point));
      ctx.beginPath();
      for(let i=0;i<8;i++)for(const axis of [1,2,4]){
        if(i&axis)continue;
        ctx.moveTo(...vertices[i]);ctx.lineTo(...vertices[i|axis]);
      }
      ctx.setLineDash(dash);ctx.strokeStyle=color;ctx.lineWidth=2;ctx.stroke();
    }
    ctx.setLineDash([]);
    ctx.font='bold 17px sans-serif';ctx.textBaseline='middle';
    const labels=[];
    for(const [point,label,color,radius,dy] of [
      [plan?.target,'箱心',cyan,8,0],[plan?.pick,'抓取','#ff91ca',12,-30],
      [plan?.settled,'落稳',mint,4,30],[liveBox?.center,'实测',violet,16,-60]
    ]){
      if(!point)continue;
      const [x,y]=xy('world',point);
      if(x<0||x>width||y<0||y>height)continue;
      // Concentric rings keep coincident anchors visible, including in the top view.
      ctx.beginPath();ctx.arc(x,y,radius,0,Math.PI*2);
      ctx.lineWidth=4;ctx.strokeStyle='#091421';ctx.stroke();
      ctx.lineWidth=2;ctx.strokeStyle=color;ctx.stroke();
      const left=x+70<=width?x+20:x-68;
      const mid=Math.max(14,Math.min(height-14,y+dy));
      const row=[0,-28,28,-56,56].map(delta=>mid+delta).find(v=>
        v>=14&&v<=height-14&&!labels.some(([u,w])=>Math.abs(u-left)<50&&Math.abs(w-v)<27));
      labels.push([left,row??mid,label,color]);
    }
    for(const [left,row,label,color] of labels){
      ctx.fillStyle='#091421';ctx.fillRect(left,row-12,48,24);
      ctx.fillStyle=color;ctx.fillText(label,left+7,row);
    }
    ctx.restore();
  }
  function draw(state,grid,points,plan,liveBox){
    const a=Math.cos(yaw),b=Math.sin(yaw),c=Math.cos(pitch),d=Math.sin(pitch);
    const project={};
    for(const [name,m] of Object.entries(state.matrices)){
      const p=new Float64Array(12);
      for(let j=0;j<4;j++){
        const x=m[j]-(j===3?center[0]:0),y=m[j+4]-(j===3?center[1]:0),z=m[j+8]-(j===3?center[2]:0);
        const toward=b*x-a*y;
        p[j]=zoom*(a*x+b*y);
        p[j+4]=zoom*(d*toward-c*z);
        p[j+8]=zoom*(c*toward+d*z);
      }
      p[3]+=width/2+pan[0];p[7]+=height/2+pan[1];project[name]=p;
    }
    function xy(name,[x,y,z]){
      const p=project[name];
      return [p[0]*x+p[1]*y+p[2]*z+p[3],p[4]*x+p[5]*y+p[6]*z+p[7]];
    }
    function line(name,start,end,color,weight=1){
      ctx.beginPath();ctx.moveTo(...xy(name,start));ctx.lineTo(...xy(name,end));
      ctx.strokeStyle=color;ctx.lineWidth=weight;ctx.stroke();
    }
    ctx.fillStyle='#091421';ctx.fillRect(0,0,width,height);
    for(let i=-10;i<=10;i++){
      line('world',[i/2,-5,0],[i/2,5,0],'#172c40');
      line('world',[-5,i/2,0],[5,i/2,0],'#172c40');
    }
    const [left,near,floor]=meta.origin;
    const floorY=meta.floorY??Math.max(...meta.hull.flat().filter(v=>Math.abs(v[2]-floor)<1e-6).map(v=>v[1]));
    if(!study && $('shell').checked){
      for(const edge of meta.hull)line('container_link',...edge,'#6a99b7',1.8);
      for(let x=left;x<=-left;x+=.1)
        line('container_link',[x,near,floor],[x,floorY,floor],'#245067');
      for(let y=near;y<=floorY;y+=.1)
        line('container_link',[left,y,floor],[-left,y,floor],'#245067');
      for(let i=0;i<4;i++)line('container_link',meta.aperture[i],meta.aperture[(i+1)%4],'#50e9d0',3);
    }
    rgba.fill(0);depth.fill(-Infinity);
    if(!study && !state.armMissing && $('arm').checked)for(const {name,local,v} of parts){
      const p=project[name];
      for(let j=0;j<v.length;j+=3){
        const x=local[j],y=local[j+1],z=local[j+2];
        v[j]=p[0]*x+p[1]*y+p[2]*z+p[3];
        v[j+1]=p[4]*x+p[5]*y+p[6]*z+p[7];
        v[j+2]=p[8]*x+p[9]*y+p[10]*z+p[11];
      }
      const color=palette[name]||[206,225,239];
      for(let i=0;i<v.length;i+=9)triangle(v,i,color);
    }
    const p=project.container_link;
    function dot(x,y,z,r,color,bias,hollow=false){
      const u=Math.round(p[0]*x+p[1]*y+p[2]*z+p[3]);
      const v=Math.round(p[4]*x+p[5]*y+p[6]*z+p[7]);
      const w=p[8]*x+p[9]*y+p[10]*z+p[11]+bias;
      for(let row=Math.max(0,v-r);row<=Math.min(height-1,v+r);row++)
        for(let col=Math.max(0,u-r);col<=Math.min(width-1,u+r);col++){
          const k=row*width+col;
          if(hollow && Math.abs(row-v)<r && Math.abs(col-u)<r)continue;
          if(w>depth[k]){depth[k]=w;rgba[k]=color}
        }
    }
    const highlighted=[];
    if(study){
      const radius=Math.max(1,Math.floor(zoom*meta.resolution*.57));
      const nx=meta.shape[1],step=meta.resolution;
      for(let j=0;j<grid.length;j++){
        const x=left+(j%nx+.5)*step,y=near+(Math.floor(j/nx)+.5)*step,z=grid[j];
        const color=state.colors[j];
        if(state.selected?.[j])highlighted.push([...xy('container_link',[x,y,z]),z]);
        dot(x,y,z,radius,color,0,state.holes?.[j]);
      }
    }else if(canvas.studySurface && $('height').checked && $('mode').value==='prescan'){
      const {width:nx,resolution:step,origin,heights,measured,holes,conflict}=canvas.studySurface;
      const r=Math.max(1,Math.ceil(zoom*step*.55));
      for(let j=0;j<heights.length;j++){
        const z=heights[j];
        if(!Number.isFinite(z))continue;
        const level=Math.max(0,Math.min(255,Math.round(255*(z-origin[2])/meta.height)));
        const color=measured[j]?0xff94f769:conflict[j]?0xff4363ff:holes[j]?0xff58d5ff:backdrop[level];
        dot(origin[0]+(j%nx+.5)*step,origin[1]+(Math.floor(j/nx)+.5)*step,z,r,color,0,holes[j]);
      }
    }else if(grid && $('height').checked){
      const nx=meta.shape[1], step=meta.resolution, r=Math.ceil(zoom*($('mode').value==='scan' ? .025 : step*.55));
      for(let j=0;j<grid.length;j++){
        if(!grid[j])continue;
        const h=(grid[j]-1)*.001;
        dot(left+(j%nx+.5)*step,near+(Math.floor(j/nx)+.5)*step,
            floor+h,r,colors[Math.min(255,Math.round(255*h/meta.height))],0);
      }
    }
    if(points && $('points').checked)for(let j=0;j<points.length;j+=3){
      dot(points[j],points[j+1],points[j+2],1,0xff84d3ff,zoom*.012);
    }
    layer.putImageData(frame,0,0);ctx.drawImage(layer.canvas,0,0);
    if(study)return {matrix:Array.from(p),centers:highlighted};
    if(project.elfin_base_link)for(const [v,label,color] of [[[.34,0,0],'X','#ff9380'],[[0,.34,0],'Y','#76df9a'],[[0,0,.34],'Z','#79bfff']]){
      line('elfin_base_link',[0,0,0],v,color,3);
      ctx.fillStyle=color;ctx.font='bold 16px monospace';ctx.fillText(label,...xy('elfin_base_link',v));
    }
    if(plan||liveBox)drawBoxes(plan,liveBox,xy);
    canvas.drawPlacements?.(xy);
  }
  const repaint=study?study.redraw:()=>redraw();
  let drag;
  canvas.oncontextmenu=e=>e.preventDefault();
  canvas.onpointerdown=e=>{canvas.setPointerCapture(e.pointerId);drag=[e.clientX,e.clientY,e.button===2]};
  canvas.onpointermove=e=>{
    if(!drag)return;
    const dx=e.clientX-drag[0],dy=e.clientY-drag[1];
    if(drag[2]){
      const k=Math.max(width/canvas.clientWidth,height/canvas.clientHeight);
      pan[0]+=dx*k;pan[1]+=dy*k;
    }else{yaw+=dx*.009;pitch=Math.max(-1.57,Math.min(Math.PI/2,pitch+dy*.009))}
    drag=[e.clientX,e.clientY,drag[2]];repaint();
  };
  canvas.onlostpointercapture=()=>drag=null;
  canvas.onwheel=e=>{e.preventDefault();zoom=Math.max(65,Math.min(850,zoom*Math.exp(-e.deltaY*.001)));repaint()};
  if(study){
    canvas.ondblclick=$('home').onclick=()=>{resetStudy(false);repaint()};
    $('top').onclick=()=>{resetStudy(true);repaint()};
    return draw;
  }
  canvas.ondblclick=$('home').onclick=()=>{yaw=.68;pitch=.39;zoom=homeZoom;center=[-.8,.2,1.12];pan=[0,0];redraw()};
  $('top').onclick=()=>{yaw=0;pitch=Math.PI/2;zoom=235;center=[-.8,0,1];pan=[0,0];redraw()};
  function focusContainer(){
    const m=meta.reference.matrices.container_link;
    center=[m[3],m[7],m[11]+meta.origin[2]+meta.height/2];yaw=.6;pitch=.55;zoom=canvas.studySurface?248:236;pan=[0,0];
  }
  $('focus').onclick=()=>{focusContainer();redraw()};
  // The model and authenticated snapshot may arrive in either order.
  canvas.focusSupport=focusContainer;
  if(canvas.studySurface)focusContainer();
  return draw;
}
