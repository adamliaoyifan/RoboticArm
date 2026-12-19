import {placementLayer,supportSurface} from './placement_layer.js';

const poses = {ALL:'全部', WDH:'WDH', DWH:'DWH', WHD:'WHD', HWD:'HWD'};
const statuses = {UNVERIFIED:'未验证', QUEUED:'排队中', PLANNING:'规划中', VERIFIED:'只读可行',
  FAILED:'规划失败', SUPERSEDED:'已被替换', HISTORICAL:'历史参考'};
const stages = ['align','pick_contact','pick_lift','carry','place_release','place_retreat'];

function validPath(path) {
  return Array.isArray(path) && path.length === stages.length &&
    stages.every((name,i) => path[i]?.name === name && Array.isArray(path[i].points) &&
      path[i].points.length >= 2 && path[i].points.every(point =>
        Array.isArray(point) && point.length === 3 && point.every(Number.isFinite)));
}

function node(tag,text) {
  const el = document.createElement(tag);
  el.textContent = text;
  return el;
}

function direction(item) {
  return (item.pose_id||'')+' '+(item.heading<180?'正向':'反向')+item.heading+'°';
}

function reasonLabel(code) {
  const labels = {coverage:'覆盖不足', outside_measured_center:'中心超出实测支撑区',
    penetration:'箱体穿入支撑面', nonhorizontal_placement_target:'侧放仅供手选，生产不接受',
    unknown_above_floor:'舱底上方有未知区域', insufficient_support:'支撑不足',
    support_centre_outside_polygon:'中心超出支撑多边形'};
  const stages = {nominal:'落位',release:'释放',approach:'接近'};
  const causes = {occupied:'空间被占用',inactive:'超出有效区域',unknown:'有未知区域',
    closed_slit:'间隙封闭',envelope:'包围盒受阻',outside_grid:'超出栅格',outside_hull:'超出舱界'};
  const stage = stages[code.split('_')[0]], cause = causes[code.slice(code.indexOf('_')+1)];
  return labels[code] || (stage && cause ? stage+cause : code);
}

function rejection(page,pose) {
  const reasons = page.rejections?.[pose]||{};
  // Most grid windows miss the plane entirely. Show what blocked the windows
  // that actually met coverage before reporting that initial screening count.
  const above = Object.entries(reasons).filter(([name,n])=>name!=='coverage' && n>0);
  const [name,count] = above.sort((a,b)=>b[1]-a[1])[0]||[];
  const summary = [];
  if (name) summary.push(reasonLabel(name)+' × '+count+' ('+name+')');
  if (reasons.coverage) summary.push('覆盖不足 × '+reasons.coverage);
  return summary.join(' · ') || page.status || '未记录淘汰原因';
}

export function attach(panel,canvas,repaint) {
  let session, page, selected, result, hover, hits;
  let expanded = false, loading = false, historical = false;
  let timer, polling, pendingClick, query = 0;
  let connected = true;
  let submitted = Promise.resolve();
  const states = new Map();
  const list = panel.querySelector('#choices'), info = panel.querySelector('#selection');
  const toggle = panel.querySelector('#expand-choices');
  const previous = panel.querySelector('#prev-choices'), next = panel.querySelector('#next-choices');
  const range = panel.querySelector('#choice-range');

  const filters = panel.querySelector('#pose-filters');
  const limit = panel.querySelector('#planning-limit'), surface = panel.querySelector('#surface-key');

  function renderFilters() {
    filters.replaceChildren();
    for (const [pose,label] of Object.entries(poses)) {
      const button = node('button',label);
      const count = page.counts?.[pose] ?? (pose==='ALL'?page.total:'—');
      button.append(node('span',count));
      button.dataset.poseId=pose;
      button.setAttribute('aria-pressed',String(page.pose_id===pose));
      if (!count) {
        button.dataset.empty='';
        button.title=rejection(page,pose);
      }
      button.onclick = () => {
        if (page?.pose_id===pose && !loading) return;
        expanded=false;
        load(0,pose);
      };
      filters.append(button);
    }
    limit.hidden=!page.planning_unavailable;
    limit.textContent=limit.hidden?'':'仅看几何 · 规划已禁用 · '+page.planning_unavailable;
  }

  function visible() {
    if (!page || loading) return [];
    const items = new Map(page.items.slice(0,expanded ? 25 : 5).map(item => [item.id,item]));
    if (page.pose_id==='ALL' && page.recommended)
      items.set(page.recommended.id,page.recommended);
    if (selected && items.has(selected.id)) items.set(selected.id,selected);
    return [...items.values()];
  }

  function describe(title,detail='',state='') {
    info.dataset.state = state;
    info.replaceChildren(node('strong',title),node('small',detail));
  }

  function render() {
    if (!page) return;
    renderFilters();
    const count = Math.min(page.offset+(expanded?25:5),page.total);
    toggle.textContent = hits ? '返回列表' : expanded ? '收起' : '展开全部';
    toggle.disabled = !hits && page.total<=5;
    previous.disabled = !expanded || !!hits || !page.offset;
    next.disabled = !expanded || !!hits || count>=page.total;
    range.textContent = page.total ? (page.offset+1)+'–'+count+' / '+page.total : '无候选';
    const scroll = list.scrollTop;
    list.replaceChildren();
    if (!page.total) {
      const empty = page.pose_id==='ALL'?Object.keys(poses).slice(1):[page.pose_id];
      for (const pose of empty) {
        const message=node('div',pose+' 无可用位置 · '+rejection(page,pose));
        message.className='empty';list.append(message);
      }
    }
    if (hits) {
      const heading = node('div','多个候选重叠，请选位置和方向');
      heading.className='group';list.append(heading);
    }
    for (const item of hits || visible()) {
      const entry = node('button',''), best = item.id === page.recommended_id;
      const active = item.id === selected?.id;
      const status = states.get(item.id);
      entry.className = 'choice';
      entry.dataset.id = item.id;
      entry.dataset.poseId = item.pose_id||'';
      entry.dataset.state = status?.state || 'UNVERIFIED';
      entry.setAttribute('aria-pressed',String(active));
      if (best) entry.dataset.best='';
      const position = item.center.map(n=>Math.round(n*1000)).join(' / ');
      entry.append(node('span',statuses[status?.state] || '未验证'),
        node('strong','#'+item.rank+' '+direction(item)+(best?' 推荐':'')),
        node('em',position+' mm　覆盖 '+(100*item.coverage).toFixed(1)+'%'));
      if (status?.state==='FAILED') entry.append(node('em',status.diagnostic));
      entry.disabled = historical || !connected;
      entry.onpointerenter = entry.onfocus = () => {hover=item;repaint()};
      entry.onpointerleave = entry.onblur = () => {hover=null;repaint()};
      entry.onclick = () => choose(item);
      list.append(entry);
    }
    list.scrollTop = scroll;
    if (!connected) describe('三维数据流中断','恢复连接后请重新选择目标。','FAILED');
    else if (historical) describe('历史规划参考','已离开观察位，重新复核后才能选位。');
    else if (result) {
      const reason = result.production_reason || selected.production_reason ||
        (['WHD','HWD'].includes(selected.pose_id)?'仅手选 · 不参与自动推荐':'ACCEPTED');
      const message = result.state === 'VERIFIED' ? '六段静态吸盘轨迹' :
        result.state === 'UNVERIFIED' ? '仅显示目标箱' :
        result.state === 'FAILED' || result.state === 'SUPERSEDED' ? result.diagnostic :
        '正在核对当前箱与放置位置';
      const release = result.display?.release;
      const height = release ? ' · 释放箱心 Z '+Math.round(release[2]*1000)+' mm' : '';
      const label=reasonLabel(reason);
      const decision=label===reason ? label : label+' ('+reason+')';
      describe('#'+selected.rank+' '+direction(selected)+' · '+statuses[result.state],
        message+height+' · 生产判定 '+decision,result.state);
    } else {
      const action=page.planning_unavailable?'点击箱框或列表查看目标箱':'点击箱框或列表进行只读规划';
      const best=page.recommended;
      describe(page.total?action:'当前姿态没有可用位置',
        (best?'推荐 #'+best.rank+' '+direction(best):'暂无推荐 · '+page.status)+' · XYZ 为世界系箱心');
    }
    repaint();
  }

  function reset(message) {
    query++;
    clearSelection();
    clearTimeout(timer);
    submitted=Promise.resolve();
    session=page=null;
    expanded=historical=loading=false;
    states.clear();list.replaceChildren();filters.replaceChildren();
    surface.hidden=limit.hidden=true;
    canvas.studySurface=null;
    previous.disabled=next.disabled=toggle.disabled=true;
    range.textContent='—';
    panel.hidden=!message;
    if (message) describe(message,'请返回选面页重新核对。','FAILED');
    repaint();
  }

  function clearSelection() {
    canvas.cancelPlacement();
    clearTimeout(pendingClick);pendingClick=null;
    clearTimeout(polling);
    if (['PLANNING','QUEUED'].includes(result?.state)) states.delete(selected.id);
    selected=result=hits=hover=null;
  }

  async function load(offset,pose_id='ALL') {
    const token = ++query;
    clearTimeout(timer);
    loading = loading || !page || page.offset!==offset || page.pose_id!==pose_id;
    if (loading) {
      clearSelection();
      list.replaceChildren();
      previous.disabled=next.disabled=toggle.disabled=true;
      list.scrollTop=0;
      describe('正在读取 '+poses[pose_id]+' …');
      repaint();
    }
    try {
      const data = await session('catalog',{catalog_id:page?.catalog_id || '',offset,pose_id});
      if (token!==query) return;
      data.pose_id ??= 'ALL';
      if ((page && data.catalog_id!==page.catalog_id) || data.offset!==offset ||
          data.pose_id!==pose_id || (pose_id!=='ALL' && data.items.some(row=>row.pose_id!==pose_id)))
        throw Error('候选已变化');
      const changed = loading || data.historical!==historical ||
        data.planning_unavailable!==page.planning_unavailable;
      page=data;loading=false;
      if (changed) {
        if (data.historical || data.planning_unavailable) clearSelection();
        historical ||= data.historical;
        render();
      }
      timer=setTimeout(()=>load(page.offset,page.pose_id),1000);
    } catch(error) {
      if (token===query) reset('目录不可用 · '+error.message);
    }
  }

  async function choose(item) {
    if (!page || loading || historical || !connected) return;
    clearSelection();
    selected=item;
    if (page.planning_unavailable) {
      result={state:'UNVERIFIED'};
      render();
      list.querySelector('[aria-pressed=true]')?.scrollIntoView({block:'nearest'});
      return;
    }
    const request_id = crypto.randomUUID();
    const ref = {catalog_id:page.catalog_id,request_id};
    result={...ref,state:'QUEUED'};
    states.set(item.id,result);render();
    list.querySelector('[aria-pressed=true]')?.scrollIntoView({block:'nearest'});

    async function submit(first) {
      try {
        // Preserve click order even when the browser opens two HTTP connections.
        const send = session;
        let reply;
        if (first) {
          const receipt = submitted.then(() => {
            if (session===send && result?.request_id===request_id)
              return send('choose',{...ref,placement_id:item.id});
          });
          submitted = receipt.catch(()=>{});
          reply = await receipt;
        } else reply = await send('progress',ref);
        if (result?.request_id!==request_id || historical) return;
        if (reply.catalog_id!==ref.catalog_id || reply.placement_id!==item.id ||
            reply.request_id!==request_id || reply.state==='UNVERIFIED' ||
            (reply.pose_id!=null && (reply.pose_id!==item.pose_id || reply.heading!==item.heading)) ||
            !Object.hasOwn(statuses,reply.state)) throw Error('结果与选位不符');
        if (reply.state==='VERIFIED' && !validPath(reply.path)) throw Error('轨迹不完整');
        const changed = result.state!==reply.state;
        result=reply;
        if (reply.state==='VERIFIED' && reply.display) selected={...item,...reply.display};
        if (reply.state==='HISTORICAL') historical=true;
        states.set(item.id,{state:reply.state,diagnostic:reply.diagnostic});
        if (changed) render();
        if (['QUEUED','PLANNING'].includes(reply.state)) polling=setTimeout(()=>submit(false),150);
      } catch(error) {
        if (result?.request_id===request_id) reset('请求已失效 · '+error.message);
      }
    }
    await submit(true);
  }

  toggle.onclick = () => {
    if (!page) return;
    if (hits) {hits=null;hover=null;render();return}
    expanded=!expanded;
    if (page.offset) load(0,page.pose_id);
    else {
      if (selected && !visible().some(row=>row.id===selected.id)) clearSelection();
      render();
    }
  };
  previous.onclick = () => load(page.offset-25,page.pose_id);
  next.onclick = () => load(page.offset+25,page.pose_id);
  const layer = placementLayer(canvas, matches => {
    if (!page || loading || historical || !connected) return;
    clearSelection();
    if (matches.length===1) {
      // Highlight immediately. Only defer the RPC so a double-click can reset the camera.
      selected=matches[0];
      result={state:'UNVERIFIED'};
      if (!page.planning_unavailable) pendingClick=setTimeout(()=>choose(matches[0]),300);
    } else {
      hits=matches.sort((a,b)=>a.rank-b.rank);
      list.scrollTop=0;
    }
    render();
  });
  canvas.addEventListener('dblclick',()=>{
    if (pendingClick || hits) {clearSelection();render()}
  });
  canvas.drawPlacements = xy => layer(xy,visible(),selected,page?.recommended_id,hover,result,historical);
  return {
    reset,
    setConnected(value) {
      if (connected===value) return;
      connected=value;
      if (!connected) {clearSelection();states.clear()}
      if (page && !loading) render();
    },
    open(call,snapshot) {
      reset();
      if (snapshot) {
        try {
          canvas.studySurface=supportSurface(snapshot);
          canvas.focusSupport?.();
        } catch(error) {
          reset(error.message);
          return;
        }
        surface.hidden=false;
        surface.replaceChildren(node('b','面 '+snapshot.face_id+' 实测支撑'),node('em',' · 孔洞'),
          node('span',' · 红色突出 · 蓝框为目标箱'));
      }
      session=call;
      panel.hidden=false;
      describe('正在载入放置候选…');
      load(0);
    }
  };
}
