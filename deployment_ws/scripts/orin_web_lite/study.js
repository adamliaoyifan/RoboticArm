import {cellAt,gridDisplay} from './study_grid.js';

const show=value=>Array.isArray(value)?value.map(show).join(' / '):
  typeof value==='object'&&value!==null?JSON.stringify(value):
  typeof value==='number'&&!Number.isInteger(value)?value.toFixed(3):String(value??'—');
const reasons={
  BUSY:'会话正在处理请求，请稍候',PAGE_REPLACED:'本页凭证已失效，请刷新',
  STALE_VIEW:'箱体或地图已更新，请重新选面',STALE_RESULT:'复核已过期',
  SOURCE_UNAVAILABLE:'读取上料数据失败，请检查服务',CAPTURE_FAILED:'重新采集失败',
  PREPARE_FAILED:'只读规划失败',UNMEASURED:'该格没有实测归属',OVERLAP:'该格属于多个面',
  OUT_OF_BOUNDS:'超出地图',INVALIDATED:'本次确认已失效',INVALID_CONFIRMATION:'请重新选面'
};
function explain(error){
  if(error.name==='TimeoutError')return '请求超时，请检查会话状态';
  return reasons[error.message]||error.message;
}
const photo=rgb=>'data:image/jpeg;base64,'+rgb;
function detection(data){
  const labels={bbox:'检测框',size_mm:'尺寸 mm',domain:'吸取域'};
  return Object.entries(data).map(([k,v])=>(labels[k]||k)+' '+show(v)).join(' · ');
}
function review(data){
  const page=$('studyReport');
  page.replaceChildren();
  function append(tag,text){
    const node=document.createElement(tag);
    if(text)node.textContent=text;
    page.append(node);
    return node;
  }
  function table(headers,rows){
    const table=append('table');
    for(const row of [headers,...rows]){
      const tr=table.insertRow();
      for(const value of row)tr.insertCell().textContent=show(value);
    }
  }
  append('h2','只读复核 · 不可执行 · '+show(data.diagnostic));
  if(data.rgb){
    append('img').src=photo(data.rgb);
    append('p','重采 · '+detection(data.detection));
  }
  append('p','首个阻塞 '+show(data.blocker)+' · 未尝试 '+show(data.untried));
  table(['方向 °','结果','已尝试','未尝试'],(data.directions||[]).map(row=>
    [row.direction,row.status,row.attempted,row.untried]));
  table(['预计覆盖','实测高度带中心余量 mm','精确同高中心余量 mm','生产判定'],[
    [data.estimated_coverage,data.measured_margin_mm,data.contact_margin_mm,data.production_decision]]);
  table(['名义落位','释放位','吸取偏移'],[[data.nominal,data.release,data.suction_offset]]);
  table(['阶段','路点','耗时 s','认证'],(data.segments||[]).map(row=>
    [row.stage,row.waypoint_count,row.duration_s,row.diagnostic]));
  page.hidden=false;
}

export async function start(){
  document.title='ORIN · 选面复核';
  const world=$('study-world');
  function switchView(visible){
    $('study').hidden=visible;
    $('world-panel').hidden=!visible;
    if(!world.src)world.src='/world';
    else world.contentWindow.dispatchEvent(new Event('study-visibility'));
  }
  window.showStudyWorld=()=>switchView(true);
  $('show-world').onclick=window.showStudyWorld;
  $('back-study').addEventListener('click',()=>switchView(false));
  const flat=$('elevation'),occ=$('occ'),confirm=$('confirm'),cancel=$('cancel');
  const status=text=>$('studyStatus').textContent=text;
  let key='',view=null,grid,paint,busy=false,reading=false,sequence=0;
  let zoom=1,warning='';
  let placement;
  function showCandidates(){
    if (!placement || !view?.placement || view.state!=='REVIEWED') return;
    const identity=ref(view), pageKey=key;
    placement.open(async (op,fields)=>{
      const reply=await request(op,{...fields,...identity},pageKey);
      if (reply.session_id!==identity.session_id || reply.version!==identity.version)
        throw Error('已切换复核会话');
      return reply;
    }, {...grid,face_id:view.face_id,mask_sha256:view.mask_sha256});
  }
  window.bindPlacement=controller=>{placement=controller;showCandidates()};
  function problem(error){
    warning=explain(error);
    if(error.message!=='PAGE_REPLACED')key='';
    reset('会话中断 · '+warning);
  }
  function resize(factor){
    zoom=Math.min(5,Math.max(.5,factor));
    flat.style.transform='scale('+zoom+')';
  }
  $('in').onclick=()=>resize(zoom*1.25);
  $('out').onclick=()=>resize(zoom/1.25);
  $('fit').onclick=()=>resize(1);
  // Confirmation includes 20 s recapture and a 43 s study response. Allow the
  // existing 65 s local bridge timeout plus the ordinary HTTP request window.
  const httpMs=5000, confirmMs=65000+httpMs;
  async function request(op,body={},pageKey=key){
    const res=await fetch('/study/'+op,{method:'POST',headers:{
      'Content-Type':'application/json','X-Study-Key':pageKey},body:JSON.stringify(body),
      signal:AbortSignal.timeout(op==='confirm'?confirmMs:httpMs)});
    if(!res.ok){
      if(res.status===403&&pageKey===key)key='revoked';
      throw Error(await res.text());
    }
    return res.json();
  }
  function reset(message){
    sequence++;
    placement?.reset(view?.state==='REVIEWED'?'复核已失效':'');
    $('reselect').hidden=true;
    view=null;
    confirm.disabled=cancel.disabled=true;
    $('studyViews').hidden=$('studyReport').hidden=true;
    $('identity').textContent='';
    status(message);
  }
  function render(next){
    const projected=paint(next);
    view=next;
    const selected=view.state==='SELECTED'&&!!view.confirmation_id;
    confirm.disabled=cancel.disabled=!selected;
    if(view.report){warning='';review(view.report)}
    status(warning|| (view.state==='REVIEWED'?'复核结束 · 结果见下方':
      selected?'请核对两幅图中的实际面号、位置和高度':
      view.state==='SELECTABLE'?(view.diagnostic?'未选中 · '+(reasons[view.diagnostic]||view.diagnostic):'点击高程图上的实测格，核对 3D OCC 高亮'):
      '正在重新采集并只读求解…'));
    flat.dispatchEvent(new CustomEvent('study-paint',{detail:projected}));
  }
  const ref=v=>({session_id:v.session_id,version:v.version});
  async function refresh(){
    if(busy||reading||key==='revoked')return;
    reading=true;
    const started=sequence;
    try{
      if(!key)key=(await request('open')).key;
      const now=await request('read');
      if(sequence!==started)return;
      if(!now.session_id){reset(now.diagnostic||'等待唯一上料');return}
      if(now.session_id===view?.session_id&&now.version===view.version&&now.state===view.state)return;
      reset('正在读取冻结快照…');
      const loaded=await request('snapshot',ref(now));
      if(loaded.session_id!==now.session_id||loaded.version!==now.version)throw Error('STALE_VIEW');
      grid=loaded;
      resize(1);
      $('rgb').src=photo(grid.rgb);
      $('detection').textContent=detection(grid.detection);
      $('identity').textContent='第 '+grid.box+' 箱 · 目标 '+grid.target+' · 源 R'+grid.source+' · 恢复 R'+grid.restored;
      $('provenance').textContent=[grid.owner,grid.epoch,grid.digest,grid.instance,grid.initial].join(' · ');
      paint=gridDisplay(grid,flat,occ);
      render(grid);
      $('studyViews').hidden=false;
    }catch(error){
      if(sequence===started||!view)problem(error);
    }finally{reading=false}
  }
  async function act(op,fields){
    if(busy||!view||!['SELECTABLE','SELECTED'].includes(view.state))return;
    const started=++sequence;
    busy=true;warning='';
    confirm.disabled=cancel.disabled=true;
    if(op==='confirm')status('正在重新采集并只读求解…');
    try{
      const next=await request(op,{...ref(view),...fields});
      if(sequence!==started)return;
      if(next.session_id!==view.session_id||next.version<view.version){
        reset('重新核对上料和地图');
        return;
      }
      render(next);
      if(next.placement){
        $('reselect').hidden=false;
        window.showStudyWorld();
        showCandidates();
      }
    }catch(error){problem(error)}
    finally{busy=false;if(!view)refresh()}
  }
  flat.onclick=event=>{
    if(!view)return;
    const cell=cellAt(flat.getBoundingClientRect(),grid,event.clientX,event.clientY);
    if(cell)act('select',{x:cell.x,y:cell.y});
  };
  $('reselect').onclick=async()=>{
    if(busy || view?.state!=='REVIEWED')return;
    busy=true;
    try{
      sequence++;
      placement?.reset();
      await request('cancel',ref(view));
      reset('请重新选面');
    }catch(error){problem(error)}
    finally{busy=false;refresh()}
  };
  cancel.onclick=()=>act('cancel');
  confirm.onclick=()=>act('confirm',{confirmation_id:view.confirmation_id});
  try{
    await refresh();
    setInterval(refresh,600);
  }catch(error){reset('连接失败，请刷新 · '+explain(error))}
  window.addEventListener('pageshow',event=>{if(event.persisted)location.reload()});
}
