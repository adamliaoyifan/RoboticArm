// Orthographic software renderer. Local meshes are downloaded once, even on
// clients with WebGL disabled. Rasterize only when a pose or the view changes.
(async function () {
  const canvas=$('world'), ctx=canvas.getContext('2d');
  const width=canvas.width, height=canvas.height;
  const frame=ctx.createImageData(width,height), rgba=new Uint32Array(frame.data.buffer);
  const depth=new Float32Array(width*height);
  const palette={container_link:[88,142,179],pedestal:[76,105,134],
    suction_panel:[255,169,60],camera_link:[32,46,60],mid360_mount_frame:[80,240,190],
    elfin_base:[78,140,186],elfin_link1:[69,156,222],elfin_link3:[69,156,222],
    elfin_link5:[69,156,222]};
  let yaw=.67,pitch=.32,zoom=180,withShell=true,drag,meta,state,parts;
  let occupied=new Float32Array(),mapLabel='',queued=false;
  const triple=(v,n=3)=>v.map(a=>a.toFixed(n)).join('   ');
  function redraw(){
    if(queued||!state||!parts)return;
    queued=true;
    requestAnimationFrame(()=>{queued=false;draw()});
  }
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
  function draw(){
    const a=Math.cos(yaw),b=Math.sin(yaw),c=Math.cos(pitch),d=Math.sin(pitch);
    // Combine each rigid transform with the view basis once per link.
    const project={};
    for(const [name,m] of Object.entries(state.matrices)){
      const p=new Float64Array(12);
      for(let j=0;j<4;j++){
        const x=m[j]+(j===3?.8:0),y=m[j+4]-(j===3?.23:0),z=m[j+8]-(j===3?1.05:0);
        const toward=b*x-a*y;
        p[j]=zoom*(a*x+b*y);
        p[j+4]=zoom*(d*toward-c*z);
        p[j+8]=zoom*(c*toward+d*z);
      }
      p[3]+=width/2;p[7]+=height/2;project[name]=p;
    }
    const xy=(name,[x,y,z])=>{
      const p=project[name];
      return [p[0]*x+p[1]*y+p[2]*z+p[3],p[4]*x+p[5]*y+p[6]*z+p[7]];
    };
    function line(name,start,end,color,weight=1){
      ctx.beginPath();ctx.moveTo(...xy(name,start));ctx.lineTo(...xy(name,end));
      ctx.strokeStyle=color;ctx.lineWidth=weight;ctx.stroke();
    }
    ctx.fillStyle='#091521';ctx.fillRect(0,0,width,height);
    for(let i=-10;i<=10;i++){
      line('world',[i/2,-5,0],[i/2,5,0],'#193347');
      line('world',[-5,i/2,0],[5,i/2,0],'#193347');
    }
    rgba.fill(0);depth.fill(-Infinity);
    for(const {name,local,v} of parts){
      if(!withShell&&name==='container_link')continue;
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
    layer.putImageData(frame,0,0);ctx.drawImage(layer.canvas,0,0);
    if(!withShell)for(const edge of meta.hull)line('container_link',...edge,'#6299b9');
    for(let i=0;i<4;i++)line('container_link',meta.aperture[i],meta.aperture[(i+1)%4],'#50e9d0',3);
    ctx.fillStyle='#ffb652';
    for(let j=0;j<occupied.length;j+=4){
      const [x,y]=xy('container_link',occupied.subarray(j,j+3));ctx.fillRect(x,y,2,2);
    }
    ctx.font='bold 16px monospace';
    for(const [v,label,color] of [[[.34,0,0],'X','#ff9380'],[[0,.34,0],'Y','#76df9a'],[[0,0,.34],'Z','#79bfff']]){
      line('elfin_base_link',[0,0,0],v,color,3);
      ctx.fillStyle=color;ctx.fillText(label,...xy('elfin_base_link',v));
    }
    ctx.fillStyle=state.live?'#62edc9':'#ffc16d';
    ctx.fillText(state.live?'JOINT STATES':'SRDF / HOME',22,32);
    if(mapLabel)ctx.fillText('OCC · '+mapLabel,22,56);
    const mini=insetCanvas.getContext('2d');
    mini.drawImage(canvas,0,0,440,216);
    mini.fillStyle='#091521';
    mini.fillRect(0,0,150,42);
    mini.font='bold 30px system-ui';
    mini.fillStyle=state.live?'#62edc9':'#ffc16d';
    mini.fillText(state.live?'关节反馈':'静态参考',10,32);
    insetCanvas.dataset.ready='yes';
    refreshInset();
  }
  const layer=document.createElement('canvas').getContext('2d');
  layer.canvas.width=width;layer.canvas.height=height;
  window.showOccupancy=(buffer,label)=>{
    occupied=new Float32Array(buffer);mapLabel=label;
    if(label){withShell=false;$('shell').textContent='显示舱体'}
    redraw();
  };
  canvas.onpointerdown=e=>{canvas.setPointerCapture(e.pointerId);drag=[e.clientX,e.clientY]};
  canvas.onpointermove=e=>{
    if(!drag)return;
    yaw+=(e.clientX-drag[0])*.009;
    pitch=Math.max(-1.57,Math.min(1.57,pitch+(e.clientY-drag[1])*.009));
    drag=[e.clientX,e.clientY];redraw();
  };
  canvas.onlostpointercapture=()=>drag=null;
  canvas.onwheel=e=>{e.preventDefault();zoom=Math.max(70,Math.min(600,zoom*Math.exp(-e.deltaY*.001)));redraw()};
  canvas.ondblclick=$('homeView').onclick=()=>{yaw=.67;pitch=.32;zoom=180;redraw()};
  $('planView').onclick=()=>{yaw=0;pitch=Math.PI/2;zoom=145;redraw()};
  $('shell').onclick=()=>{withShell=!withShell;$('shell').textContent=withShell?'隐藏舱体':'显示舱体';redraw()};
  try{
    const responses=await Promise.all([fetch('/scene/meta'),fetch('/scene/mesh')]);
    if(responses.some(r=>!r.ok))throw Error('请检查 URDF 和仿真资源');
    meta=await responses[0].json();
    const raw=new Float32Array(await responses[1].arrayBuffer());
    let offset=0;
    parts=meta.parts.map(([name,size])=>{
      const local=raw.subarray(offset,offset+size);offset+=size;
      return {name,local,v:new Float32Array(size)};
    });
    $('relative').textContent=triple(meta.xyz);$('rotation').textContent=triple(meta.rpy,2);
    $('door').textContent=triple(meta.opening);$('site').textContent=meta.config;
    $('assetInfo').textContent=meta.model+' · S20 / 吸盘 / D555 / Mid-360　拖动旋转，滚轮缩放';
  }catch(e){$('assetInfo').textContent=e.message;return}
  loop(async()=>{
    try{
      const res=await fetch('/scene/state',{cache:'no-store',signal:AbortSignal.timeout(1500)});
      if(!res.ok)throw Error();
      const s=await res.json();
      $('poseStatus').style.color=s.live?'#61e5c1':'#ffc16d';
      $('poseStatus').textContent=s.live?s.reason:'静态参考 · '+s.reason;
      if(!state||state.live!==s.live||s.angles.some((a,i)=>a!==state.angles[i])){
        state=s;
        $('joints').innerHTML=s.angles.map((angle,i)=>'<div>J'+(i+1)+'<br>'+angle.toFixed(1)+'°</div>').join('');
        $('tool').textContent=triple(s.tcp);
        $('toolTitle').textContent=(s.live?'':'参考')+'吸盘接触点 · ULD 系 XYZ / m';
        redraw();
      }
    }catch(e){delete insetCanvas.dataset.ready;refreshInset();$('poseStatus').textContent='连接中断 · 状态无效';state=null;ctx.clearRect(0,0,width,height);$('joints').textContent='—';$('tool').textContent='—'}
  },200);
})();
