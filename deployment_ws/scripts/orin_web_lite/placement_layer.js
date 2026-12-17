// World metres, ordered around local -H and +H faces. On its side +D faces up.
const topFaces = {WDH:1,DWH:1,WHD:4,HWD:4};
const edges = [[0,1],[1,2],[2,3],[3,0],[4,5],[5,6],[6,7],[7,4],[0,4],[1,5],[2,6],[3,7]];
const faces = [[0,1,2,3],[4,5,6,7],[0,1,5,4],[1,2,6,5],[2,3,7,6],[3,0,4,7]];

function polygon(vertices, face) {
  const shape = new Path2D();
  for (const i of face) shape.lineTo(...vertices[i]);
  shape.closePath();
  return shape;
}

function arrow(ctx, v, label, color) {
  const x = (v[0][0]+v[3][0])/2, y = (v[0][1]+v[3][1])/2;
  const dx = (v[1][0]+v[2][0])/2-x, dy = (v[1][1]+v[2][1])/2-y;
  ctx.save();
  ctx.translate(x+dx*.88, y+dy*.88);
  ctx.rotate(Math.atan2(dy,dx));
  ctx.fillStyle = color;
  ctx.beginPath();
  ctx.moveTo(0,0); ctx.lineTo(-14,-7); ctx.lineTo(-11,0); ctx.lineTo(-14,7);
  if (label) {
    ctx.lineWidth = 4;
    ctx.strokeStyle = '#07121e';
    ctx.stroke();
  }
  ctx.fill();
  ctx.restore();
  if (label) {
    ctx.fillStyle = color;
    ctx.font = 'bold 19px system-ui';
    ctx.lineWidth = 5;
    ctx.textAlign = 'center';
    ctx.strokeStyle = '#07121e';
    const top = Math.min(...v.map(point=>point[1]))-8;
    ctx.strokeText(label,x+dx/2,top);
    ctx.fillText(label,x+dx/2,top);
  }
}

export function pointerInCanvas(canvas,event) {
  const r = canvas.getBoundingClientRect();
  const scale = Math.min(r.width/canvas.width, r.height/canvas.height);
  return [(event.clientX-r.left-r.width/2)/scale+canvas.width/2,
          (event.clientY-r.top-r.height/2)/scale+canvas.height/2];
}

export function placementLayer(canvas, select) {
  const ctx = canvas.getContext('2d');
  let regions = [], start, pending;
  canvas.cancelPlacement = () => {clearTimeout(pending);start=null};
  canvas.addEventListener('dblclick',canvas.cancelPlacement);
  canvas.addEventListener('pointerdown', e => {
    start = e.button === 0 ? [e.clientX,e.clientY] : null;
  });
  canvas.addEventListener('pointermove', e => {
    if (start && (e.clientX!==start[0] || e.clientY!==start[1])) start = null;
  });
  canvas.addEventListener('pointercancel', () => {start=null});
  canvas.addEventListener('pointerup', e => {
    if (!start || e.button !== 0) return;
    start = null;
    const [x,y] = pointerInCanvas(canvas,e);
    const hits = regions.filter(r => r.faces.some(f => ctx.isPointInPath(f,x,y)));
    clearTimeout(pending);
    if (hits.length) {
      // Allow the canvas double-click reset to cancel a pending choice.
      pending=setTimeout(()=>select(hits.map(r => r.item)),300);
    }
  });
  return function draw(xy,items,selected,recommended,hover,result,historical) {
    const project = point => xy('world',point);
    regions = [];
    ctx.save();
    const priority = item => item.id === hover?.id ? 3 : item.id === selected?.id ? 2 : item.id === recommended ? 1 : 0;
    const drawn = new Set();
    for (const item of items.sort((a,b) => priority(a)-priority(b))) {
      const chosen = item.id === selected?.id, best = item.id === recommended;
      const color = chosen ? (result?.state === 'VERIFIED' ? '#62f0b9' :
        result?.state === 'FAILED' ? '#ff887e' : '#f1fbff') : best ? '#ffd165' : '#70b8ff';
      const v = item.corners.map(project);
      const surfaces = faces.map(face => polygon(v,face));
      regions.push({item,faces:surfaces});
      const footprint = item.center.join(',')+'/'+item.pose_id+'/'+(item.heading%180);
      const top = topFaces[item.pose_id] ?? 1;
      if (!drawn.has(footprint) || priority(item)) {
        ctx.fillStyle = color+(priority(item) ? '38' : '0e');
        ctx.fill(surfaces[top]);
        ctx.lineWidth = item.id === hover?.id ? 4 : chosen || best ? 2.8 : 1.2;
        ctx.strokeStyle = color;
        ctx.setLineDash(chosen || best ? [] : [5,4]);
        ctx.beginPath();
        for (const [a,b] of edges) {ctx.moveTo(...v[a]);ctx.lineTo(...v[b])}
        ctx.stroke();
        drawn.add(footprint);
      }
      ctx.setLineDash([]);
      const lid = top===4 ? [3,2,6,7] : faces[top];
      const label = '#'+item.rank+' · '+(item.pose_id||'')+' '+item.heading+'°';
      const focus = hover?.id || selected?.id || recommended;
      if (!focus || item.id===focus)
        arrow(ctx,lid.map(i=>v[i]),focus ? label : '',color);
    }
    if (!historical && result?.state === 'VERIFIED') {
      if (result.display?.release) {
        const [x,y]=project(result.display.release);
        ctx.strokeStyle='#ffcc75';ctx.lineWidth=2;
        ctx.beginPath();ctx.arc(x,y,6,0,Math.PI*2);ctx.stroke();
      }
      for (const leg of result.path) {
        ctx.beginPath();
        for (const point of leg.points) ctx.lineTo(...project(point));
        ctx.lineWidth=6;ctx.strokeStyle='#07121eb0';ctx.stroke();
        ctx.lineWidth=3;ctx.strokeStyle='#66ffd6';ctx.stroke();
        const p = project(leg.points.at(-1));
        ctx.beginPath();ctx.arc(...p,4,0,Math.PI*2);ctx.fillStyle=ctx.strokeStyle;ctx.fill();
      }
    }
    ctx.restore();
  };
}

// The selected mask and OCC column tops come from the same authenticated snapshot
// as the face picker. Unknown cells are never turned into measured floor points.
export function supportSurface(snapshot) {
  const {width,height,resolution,origin,face_id,mask_sha256} = snapshot;
  const face = snapshot.faces.find(f=>f.face_id===face_id && f.mask_sha256===mask_sha256);
  if (!face) throw Error('支撑面摘要不一致');
  const bytes = data=>Uint8Array.from(atob(data),c=>c.charCodeAt(0));
  const heights = new Float32Array(bytes(snapshot.heights).buffer);
  const measured = bytes(face.measured), holes = bytes(face.inferred), conflict = bytes(face.conflict);
  if ([heights,measured,holes,conflict].some(values=>values.length!==width*height))
    throw Error('支撑面与高程尺寸不符');
  if (face.inferred_z) {
    let k = 0;
    for (let i=0;i<holes.length;i++) {
      if (holes[i]) heights[i]=face.inferred_z[k++];
    }
    if (face.inferred_z.length!==k || !face.inferred_z.every(Number.isFinite))
      throw Error('孔洞高度与选面不符');
  }
  return {width,resolution,origin,heights,measured,holes,conflict};
}
