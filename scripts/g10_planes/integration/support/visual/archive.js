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

// The camera stays above the floor. A voxel with neighbours on all three
// camera-facing faces has no exposed surface from that octant.
const exterior=new Map();
function visibleOrder(signX,signY){
  const key=signX+2*signY;
  if(exterior.has(key))return exterior.get(key);
  const nx=W/pitch,ny=D/pitch,plane=(nx+2)*(ny+2);
  const cells=new Uint8Array(plane*(Math.ceil(H/pitch)+1));
  const index=i=>occupied[i]+1+(nx+2)*(occupied[i+1]+1)+plane*occupied[i+2];
  const order=voxelOrder(signX,signY);
  for(const i of order)cells[index(i)]=1;
  exterior.set(key,order.filter(i=>{
    const k=index(i);
    return !cells[k+signX] || !cells[k+(nx+2)*signY] || !cells[k+plane];
  }));
  return exterior.get(key);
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
  for(const i of visibleOrder(signX,signY)){
    const z=occupied[i+2],a=point((occupied[i]+.5)*pitch,(occupied[i+1]+.5)*pitch,(z+.5)*pitch);
    if(a[0]<-radius||a[0]>width+radius||a[1]<-radius||a[1]>height+radius)continue;
    ctx.drawImage(sprite(Math.min(14,Math.floor(z/6))),a[0]-radius,a[1]-radius,2*radius,2*radius);
  }
}
function drawScene(canvas,p,camera,ghost){
  const {ctx,width,height}=surface(canvas),cam=project(camera,width,height,p);
  frame(ctx,cam,camera.preset==='full');
  drawVoxels(ctx,cam,width,height);
  drawGhost(ctx,cam,p,ghost);
}
