const bytes = text => Uint8Array.from(atob(text), ch => ch.charCodeAt(0));
const occupied = bytes(data.voxels), tops = bytes(data.tops);
const W=1490, D=1970, H=data.ceiling-data.origin[2], pitch=data.pitch;
const colors = {
  contact:'#00f4da', band:'#ffd267', lower:'#486886', unknown:'#c296ff',
  above:'#ff4069', proved:'#3ef497', seam:'#344b66'
};
const names = {
  contact:'同高', band:'低 1–20 mm', lower:'更低', unknown:'未知',
  above:'穿入', proved:'保证接触', seam:'箱缝'
};
function eachCell(p, visit){
  if(p.rects){
    for(const [x,y,u,v,body] of p.rects){
      const guard=p.guard && x===p.guardXY[0] && y===p.guardXY[1];
      const surface=p.guard?'contact':'proved';
      visit(x,y,u,v,guard?'unknown':body==='seam'?'seam':surface);
    }
    return;
  }
  const [x,y,z]=p.base,[w,d]=p.extent;
  for(let a=Math.floor(x/pitch)*pitch; a<x+w; a+=pitch){
    for(let b=Math.floor(y/pitch)*pitch; b<y+d; b+=pitch){
      const level=tops[(b/pitch)*(W/pitch)+a/pitch];
      const gap=z-Math.min(level*pitch,H);
      const kind=level===255?'unknown':level===0?'lower':gap<0?'above':
                 gap===0?'contact':gap<=20?'band':'lower';
      visit(Math.max(a,x),Math.max(b,y),Math.min(a+pitch,x+w),Math.min(b+pitch,y+d),kind);
    }
  }
}
function areas(p){
  const totals=p.rects?{[p.guard?'contact':'proved']:0,seam:0,unknown:0}:
                      {contact:0,band:0,lower:0,unknown:0,above:0};
  eachCell(p,(a,b,c,d,kind)=>{totals[kind]+=(c-a)*(d-b)});
  return totals;
}
