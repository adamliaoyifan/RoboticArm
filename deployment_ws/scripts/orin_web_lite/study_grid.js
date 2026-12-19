// Client coordinates and getBoundingClientRect both use CSS pixels, even at DPR 2.
export function cellAt(rect, grid, clientX, clientY){
  const u=(clientX-rect.left)*grid.width/rect.width;
  const v=(rect.top+rect.height-clientY)*grid.height/rect.height;
  if(!(u>=0&&u<grid.width&&v>=0&&v<grid.height))return null;
  const x=Math.floor(u),y=Math.floor(v);
  return {x,y,xy:[grid.origin[0]+u*grid.resolution,grid.origin[1]+v*grid.resolution]};
}

const bytes=text=>Uint8Array.from(atob(text),c=>c.charCodeAt(0));
const identity=[1,0,0,0,0,1,0,0,0,0,1,0];
const matrices={world:identity,container_link:identity};
const rgb=(r,g,b)=>(255<<24)|(b<<16)|(g<<8)|r;
const measured=rgb(105,247,148),hole=rgb(255,213,88),conflict=rgb(255,99,67);
const unknown=rgb(84,105,126),inactive=rgb(22,34,51);

export function gridDisplay(grid,flat,occ){
  const {origin,width,height,resolution:step,range}=grid;
  const heights=new Float32Array(bytes(grid.heights).buffer);
  const outside=bytes(grid.inactive);
  const base=Uint32Array.from(heights,(z,i)=>{
    if(outside[i])return inactive;
    if(!Number.isFinite(z))return unknown;
    const t=Math.max(0,Math.min(1,(z-origin[2])/range));
    return rgb(27+50*t,74+132*t,145+80*t);
  });
  const projection=heights.map(z=>Number.isFinite(z)?z:origin[2]);
  const faces=grid.faces.map(f=>{
    const mask=bytes(f.measured),samples=heights.filter((z,i)=>mask[i]);
    const holes=bytes(f.inferred),conflicts=bytes(f.conflict);
    const count=values=>values.reduce((n,x)=>n+x,0);
    const summary='面 '+f.face_id+' · '+samples.length+' 格 · '+Math.min(...samples).toFixed(3)+'–'+
      Math.max(...samples).toFixed(3)+' m · 孔洞 '+count(holes)+' · 突出 '+count(conflicts);
    return {...f,mask,holes,conflicts,summary};
  });
  const scale=5;
  flat.width=scale*width;flat.height=scale*height;
  const ctx=flat.getContext('2d'),image=ctx.createImageData(flat.width,flat.height);
  const pixels=new Uint32Array(image.data.buffer);
  const state={matrices,colors:base};
  const study={center:[origin[0]+width*step/2,origin[1]+height*step/2,origin[2]+range/2],
    topZoom:occ.width*.95/(Math.max(width,height)*step),redraw:()=>draw(state,projection)};
  const draw=renderer(occ,{parts:[],origin,shape:[height,width],resolution:step,
    floorY:origin[1]+height*step,study},null,occ.width*.9/Math.hypot(width*step,height*step,range));
  return function paint(view){
    const face=faces.find(f=>f.face_id===view.face_id&&f.mask_sha256===view.mask_sha256);
    if(view.face_id&&!face)throw Error('面摘要不一致');
    state.selected=face?.mask;
    state.holes=face?.holes;
    state.colors=face?base.map((c,j)=>face.mask[j]?measured:
      face.conflicts[j]?conflict:face.holes[j]?hole:c):base;
    for(let j=0;j<base.length;j++){
      const left=(j%width)*scale,top=(height-1-Math.floor(j/width))*scale;
      for(let y=0;y<scale;y++){
        const offset=(top+y)*flat.width+left;
        pixels.fill(state.colors[j],offset,offset+scale);
        if(state.colors[j]===hole&&y>0&&y<scale-1)pixels.fill(base[j],offset+1,offset+scale-1);
      }
    }
    ctx.putImageData(image,0,0);
    const projected=draw(state,projection);
    const label=face?.summary||'请在高程图点选实测格';
    $('flatSummary').textContent=label;
    $('occSummary').textContent=face?.summary||'左键旋转 · 右键平移 · 滚轮缩放';
    return projected;
  };
}
