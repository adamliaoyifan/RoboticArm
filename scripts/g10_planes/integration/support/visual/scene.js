// Container coordinates are millimetres relative to the rear, negative-Y floor corner.
const bytes = text => Uint8Array.from(atob(text), ch => ch.charCodeAt(0));
const occupied = bytes(data.voxels), tops = bytes(data.tops);
const colors = {contact:'#22e4a2', lower:'#5c7796', unknown:'#ffb450'};
const W=1490, D=1970, H=data.ceiling-data.origin[2], pitch=data.pitch;
const cellAt = (x,y) => tops[Math.floor(y/pitch)*(W/pitch)+Math.floor(x/pitch)];
const category = (value,z) => value===255?'unknown':value*pitch===z?'contact':'lower';
function eachCell(p, visit){
  const [x,y,z]=p.base,[w,d]=p.extent;
  for(let a=Math.floor(x/pitch)*pitch; a<x+w; a+=pitch){
    for(let b=Math.floor(y/pitch)*pitch; b<y+d; b+=pitch){
      visit(Math.max(a,x),Math.max(b,y),Math.min(a+pitch,x+w),Math.min(b+pitch,y+d),
            category(cellAt(a,b),z));
    }
  }
}
function surface(canvas){
  const r=canvas.getBoundingClientRect(), dpi=Math.max(1.5,Math.min(3,window.devicePixelRatio));
  canvas.width=Math.round(r.width*dpi); canvas.height=Math.round(r.height*dpi);
  const ctx=canvas.getContext('2d');
  ctx.scale(canvas.width/r.width,canvas.height/r.height);
  return {ctx, width:r.width, height:r.height};
}
function polygon(ctx,points,fill,stroke,width=1,closed=true){
  ctx.beginPath();
  for(const point of points) ctx.lineTo(point[0],point[1]);
  if(closed)ctx.closePath();
  if(fill){ctx.fillStyle=fill;ctx.fill()}
  if(stroke){ctx.strokeStyle=stroke;ctx.lineWidth=width;ctx.stroke()}
}
function drawLocator(canvas,p){
  const {ctx,width,height}=surface(canvas),sx=width/W,sy=height/D;
  ctx.fillStyle='#283c51';ctx.fillRect(0,0,width,height);
  for(let j=0;j<D/pitch;j++)for(let i=0;i<W/pitch;i++){
    const z=tops[j*149+i];
    if(!z || z===255)continue;
    ctx.fillStyle=z>50?'#93aac1':'#526e89';
    ctx.fillRect(i*pitch*sx,(D-(j+1)*pitch)*sy,pitch*sx+.12,pitch*sy+.12);
  }
  const [x,y]=p.base,[w,d]=p.extent;
  ctx.fillStyle='#45f4c580';ctx.strokeStyle='#70ffdf';ctx.lineWidth=1.6;
  ctx.fillRect(x*sx,(D-y-d)*sy,w*sx,d*sy);ctx.strokeRect(x*sx,(D-y-d)*sy,w*sx,d*sy);
}
// The same clipped rectangles drive the box underside, orthographic chart and pose tiles.
function drawBottom(canvas,p,chart=false){
  const {ctx,width,height}=surface(canvas),[w,d]=p.extent,[x,y]=p.base;
  const k=Math.min((width-4)/w,(height-(chart?31:4))/d);
  const left=(width-w*k)/2,up=(height-d*k-(chart?21:0))/2;
  ctx.fillStyle=colors.lower;ctx.fillRect(left,up,w*k,d*k);
  eachCell(p,(a,b,c,e,kind)=>{
    ctx.fillStyle=colors[kind];
    ctx.fillRect(left+(a-x)*k,up+(y+d-e)*k,(c-a)*k+.15,(e-b)*k+.15);
  });
  ctx.strokeStyle='#253f5680';ctx.lineWidth=.8;
  ctx.strokeRect(left,up,w*k,d*k);
  if(chart){
    ctx.lineWidth=.55;ctx.strokeStyle='#142a433b';ctx.beginPath();
    for(let a=10;a<w;a+=10){ctx.moveTo(left+a*k,up);ctx.lineTo(left+a*k,up+d*k)}
    for(let a=10;a<d;a+=10){ctx.moveTo(left,up+a*k);ctx.lineTo(left+w*k,up+a*k)}
    ctx.stroke();
    ctx.fillStyle='#536980';ctx.font='12px sans-serif';ctx.textAlign='center';
    ctx.fillText('俯视   +Y ↑    +X →',width/2,up+d*k+18);
  }
  return {left,up,k};
}
function makeCamera(p,preset){
  const full=preset==='full',top=preset==='top';
  const [w,d,h]=p.extent;
  return {azimuth:top?-Math.PI/2:-.69, tilt:top?Math.PI/2:full?.89:.79,
          focus:full?[W/2,D/2,585]:p.base.map((v,i)=>v+p.extent[i]/2),
          zoom:1,preset};
}
function project(camera,width,height,p){
  const {azimuth,tilt,focus,zoom,preset}=camera;
  const c=Math.cos(azimuth),s=Math.sin(azimuth),u=Math.sin(tilt),v=Math.cos(tilt);
  const [w,d,h]=preset==='full'?[W,D,H]:p.extent;
  const spaceX=Math.abs(s)*w+Math.abs(c)*d;
  const spaceY=u*(Math.abs(c)*w+Math.abs(s)*d)+h*v;
  const padTop=camera.tile?60:width<650?110:73;
  const fit=Math.min((width-70)/spaceX,(height-padTop-64)/spaceY);
  const scale=fit*zoom*(preset==='full'?.99:.87);
  const vector=(x,y,z)=>[scale*(-s*x+c*y),scale*(u*(c*x+s*y)-v*z)];
  const anchor=vector(...focus);
  const midX=width/2-anchor[0],midY=(padTop+height-53)/2-anchor[1];
  return {scale,c,s,vector,point(x,y,z){
    return [midX+scale*(-s*x+c*y),midY+scale*(u*(c*x+s*y)-v*z)];
  }};
}
function frame(ctx,cam,full){
  const {point}=cam;
  const line=(a,b,color,width=1)=>polygon(ctx,[point(...a),point(...b)],null,color,width,false);
  const floor=[[0,0,0],[W,0,0],[W,1535,0],[0,1535,0]];
  polygon(ctx,floor.map(q=>point(...q)),'#2a435b','#6c87a4',1.3);
  polygon(ctx,[[0,1535,0],[W,1535,0],[W,D,370],[0,D,370]].map(q=>point(...q)),'#263d53','#5b728c');
  for(let x=0;x<=W;x+=100)line([x,0,0],[x,1535,0],'#58718995',.75);
  for(let y=0;y<=1535;y+=100)line([0,y,0],[W,y,0],'#58718995',.75);
  if(!full)return;
  ctx.setLineDash([5,5]);
  for(const x of [0,W])for(const y of [0,D]){
    line([x,y,y?370:0],[x,y,H],'#7193ae9e');
    line([x,y,H],[x,D-y,H],'#7193ae60');
    line([x,y,H],[W-x,y,H],'#7193ae60');
  }
  ctx.setLineDash([]);
}
const orders = new Map();
function voxelOrder(signX,signY){
  const key = signX+2*signY;
  if(!orders.has(key)){
    const order = Array.from({length:occupied.length/3},(_,i)=>3*i);
    order.sort((a,b)=>occupied[a+2]-occupied[b+2] ||
                  signY*(occupied[a+1]-occupied[b+1]) || signX*(occupied[a]-occupied[b]));
    orders.set(key,order);
  }
  return orders.get(key);
}
// Paint only occupied voxels, from lower to higher layers, far to near within each layer.
function drawVoxels(ctx,cam,width,height){
  const {vector,point,scale,c,s}=cam;
  const signX=c>0?1:-1,signY=s>0?1:-1,edge=pitch*scale;
  const tiles=new Map(),radius=Math.ceil(edge*1.5)+2;
  function sprite(band){
    if(tiles.has(band))return tiles.get(band);
    const tile=document.createElement('canvas'),res=2;
    tile.width=tile.height=2*radius*res;
    const pen=tile.getContext('2d');pen.scale(res,res);pen.translate(radius,radius);
    const corner=(x,y,z)=>vector(x*signX*pitch/2,y*signY*pitch/2,z*pitch/2);
    const face=(points,l)=>polygon(pen,points.map(q=>corner(...q)),
                                     'hsl(209,21%,'+(l+band)+'%)','rgba(22,41,62,.20)',.32);
    face([[1,-1,-1],[1,1,-1],[1,1,1],[1,-1,1]],37);
    face([[-1,1,-1],[1,1,-1],[1,1,1],[-1,1,1]],47);
    face([[-1,-1,1],[-1,1,1],[1,1,1],[1,-1,1]],60);
    tiles.set(band,tile);return tile;
  }
  for(const i of voxelOrder(signX,signY)){
    const z=occupied[i+2],a=point((occupied[i]+.5)*pitch,(occupied[i+1]+.5)*pitch,(z+.5)*pitch);
    if(a[0]<-radius||a[0]>width+radius||a[1]<-radius||a[1]>height+radius)continue;
    ctx.drawImage(sprite(Math.min(14,Math.floor(z/6))),a[0]-radius,a[1]-radius,2*radius,2*radius);
  }
}
function drawGhost(ctx,cam,p,ghost){
  const {point,c,s}=cam;
  const [x,y,z]=p.base,[w,d,h]=p.extent;
  const rect=(a,b,i,j,t)=>[[a,b,t],[i,b,t],[i,j,t],[a,j,t]].map(q=>point(...q));
  const base=rect(x,y,x+w,y+d,z),roof=rect(x,y,x+w,y+d,z+h);
  ctx.lineJoin='round';
  polygon(ctx,base,'#1a344e','#061a2d',4);
  eachCell(p,(a,b,i,j,kind)=>{
    const color=colors[kind];
    polygon(ctx,rect(a,b,i,j,z),color,color,.52);
  });
  polygon(ctx,base,null,'#b2f9fc',1.7);
  if(!ghost)return;
  const sides=[s<0,c>0,s>0,c<0];
  for(let i=0;i<4;i++){
    const j=(i+1)%4;
    polygon(ctx,[base[i],base[j],roof[j],roof[i]],sides[i]?'#31a3ff1b':'#31a3ff0a');
    ctx.setLineDash(sides[i]||sides[(i+3)%4]?[]:[4,5]);
    polygon(ctx,[base[i],roof[i]],null,'#81d5ff',1.8,false);
  }
  ctx.setLineDash([]);
  polygon(ctx,roof,'#42b5ff36','#92dcff',2);
  for(const a of [...roof,...base]){
    ctx.fillStyle='#e2f8ff';ctx.beginPath();ctx.arc(...a,2.4,0,Math.PI*2);ctx.fill();
  }
}
function drawScene(canvas,p,camera,ghost){
  const {ctx,width,height}=surface(canvas),cam=project(camera,width,height,p);
  frame(ctx,cam,camera.preset==='full');
  drawVoxels(ctx,cam,width,height);
  drawGhost(ctx,cam,p,ghost);
}
