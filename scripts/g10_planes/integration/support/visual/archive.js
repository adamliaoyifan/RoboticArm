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

// Paint only occupied voxels, from lower to higher layers, far to near within each layer.
function drawVoxels(ctx,cam,width,height){
  const {vector,point,scale,c,s}=cam;
  const signX=c>0?1:-1,signY=s>0?1:-1,edge=pitch*scale;
  const tiles=new Map(),radius=Math.ceil(edge*1.5)+2;
  // Rasterize each shade at backing-store resolution once. Firefox otherwise
  // resamples the same sprite for every visible voxel.
  const {a:pixelX,d:pixelY}=ctx.getTransform();
  const halfX=Math.ceil(radius*pixelX),halfY=Math.ceil(radius*pixelY);
  function sprite(band){
    if(tiles.has(band))return tiles.get(band);
    const tile=document.createElement('canvas');
    tile.width=2*halfX;tile.height=2*halfY;
    const pen=tile.getContext('2d');
    pen.translate(halfX,halfY);pen.scale(pixelX,pixelY);
    const corner=(x,y,z)=>vector(x*signX*pitch/2,y*signY*pitch/2,z*pitch/2);
    const face=(points,l)=>polygon(pen,points.map(q=>corner(...q)),
                                     'hsl(209,21%,'+(l+band)+'%)','rgba(22,41,62,.20)',.32);
    face([[1,-1,-1],[1,1,-1],[1,1,1],[1,-1,1]],37);
    face([[-1,1,-1],[1,1,-1],[1,1,1],[-1,1,1]],47);
    face([[-1,-1,1],[-1,1,1],[1,1,1],[1,-1,1]],60);
    tiles.set(band,tile);return tile;
  }
  ctx.save();
  ctx.resetTransform();
  for(const i of voxelOrder(signX,signY)){
    const z=occupied[i+2],a=point((occupied[i]+.5)*pitch,(occupied[i+1]+.5)*pitch,(z+.5)*pitch);
    if(a[0]<-radius||a[0]>width+radius||a[1]<-radius||a[1]>height+radius)continue;
    ctx.drawImage(sprite(Math.min(14,Math.floor(z/6))),
                  Math.round(a[0]*pixelX)-halfX,Math.round(a[1]*pixelY)-halfY);
  }
  ctx.restore();
}
function drawScene(canvas,p,camera,ghost){
  const {ctx,width,height}=surface(canvas),cam=project(camera,width,height,p);
  frame(ctx,cam,camera.preset==='full');
  drawVoxels(ctx,cam,width,height);
  drawGhost(ctx,cam,p,ghost);
}
