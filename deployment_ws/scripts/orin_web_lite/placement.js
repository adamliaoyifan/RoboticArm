import {placementLayer} from './placement_layer.js';

const statuses = {QUEUED:'排队中', PLANNING:'规划中', VERIFIED:'只读可行',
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

export function attach(panel,canvas,repaint) {
  let session, page, selected, result, hover, hits;
  let expanded = false, loading = false, historical = false;
  let timer, polling, query = 0;
  let submitted = Promise.resolve();
  const states = new Map();
  const list = panel.querySelector('#choices'), info = panel.querySelector('#selection');
  const toggle = panel.querySelector('#expand-choices');
  const previous = panel.querySelector('#prev-choices'), next = panel.querySelector('#next-choices');
  const range = panel.querySelector('#choice-range');

  function visible() {
    if (!page) return [];
    const items = new Map(page.items.slice(0,expanded ? 25 : 5).map(item => [item.id,item]));
    for (const item of [page.recommended,selected]) {
      if (item) items.set(item.id,item);
    }
    return [...items.values()];
  }

  function describe(title,detail='',state='') {
    info.dataset.state = state;
    info.replaceChildren(node('strong',title),node('small',detail));
  }

  function render() {
    if (!page) return;
    const count = Math.min(page.offset+(expanded?25:5),page.total);
    toggle.textContent = hits ? '返回列表' : expanded ? '收起' : '展开全部';
    toggle.disabled = !hits && page.total<=5;
    previous.disabled = !expanded || !!hits || loading || !page.offset;
    next.disabled = !expanded || !!hits || loading || count>=page.total;
    range.textContent = page.total ? (page.offset+1)+'–'+count+' / '+page.total : '无候选';
    const scroll = list.scrollTop;
    list.replaceChildren();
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
      entry.dataset.state = status?.state || 'UNVERIFIED';
      entry.setAttribute('aria-pressed',String(active));
      if (best) entry.dataset.best='';
      const position = item.center.map(n=>Math.round(n*1000)).join(' / ');
      entry.append(node('span',statuses[status?.state] || '未验证'),
        node('strong','#'+item.rank+'　'+item.heading+'°'+(best?'　推荐':'')),
        node('em',position+' mm　覆盖 '+(100*item.coverage).toFixed(1)+'%'));
      if (status?.state==='FAILED') entry.append(node('em',status.diagnostic));
      entry.disabled = historical;
      entry.onpointerenter = entry.onfocus = () => {hover=item;repaint()};
      entry.onpointerleave = entry.onblur = () => {hover=null;repaint()};
      entry.onclick = () => choose(item);
      list.append(entry);
    }
    list.scrollTop = scroll;
    if (historical) describe('历史规划参考','已离开观察位，重新复核后才能选位。');
    else if (result) {
      const reason = result.production_reason || selected.production_reason || 'ACCEPTED';
      const message = result.state === 'VERIFIED' ? '六段静态吸盘轨迹' :
        result.state === 'FAILED' ? result.diagnostic : '正在核对当前箱与放置位置';
      const release = result.display?.release;
      const height = release ? ' · 释放箱心 Z '+Math.round(release[2]*1000)+' mm' : '';
      describe('#'+selected.rank+' · '+statuses[result.state],message+height+' · 生产判定 '+reason,result.state);
    } else describe(page.total ? '点击箱框或列表进行只读规划' : '当前面没有可用候选',
      (page.recommended_id?'金色为推荐位':'暂无推荐 · '+page.status)+' · XYZ 为世界系箱心');
    repaint();
  }

  function reset(message) {
    query++;
    canvas.cancelPlacement();
    clearTimeout(timer);clearTimeout(polling);
    session=page=result=selected=hover=hits=null;
    expanded=historical=loading=false;
    states.clear();list.replaceChildren();
    previous.disabled=next.disabled=toggle.disabled=true;
    range.textContent='—';
    panel.hidden=!message;
    if (message) describe(message,'请返回选面页重新核对。','FAILED');
    repaint();
  }

  async function load(offset) {
    if (page && page.offset!==offset) canvas.cancelPlacement();
    const token = ++query;
    clearTimeout(timer);
    loading=true;
    try {
      const data = await session('catalog',{catalog_id:page?.catalog_id || '',offset});
      if (token!==query) return;
      if (page && data.catalog_id!==page.catalog_id) throw Error('候选已变化');
      const changed = !page || page.offset!==offset || data.historical!==historical;
      if (!page || page.offset!==offset) list.scrollTop=0;
      page=data;loading=false;
      if (data.historical) {
        clearTimeout(polling);
        historical=true;
      }
      if (changed) {hover=null;render()}
      timer=setTimeout(()=>load(page.offset),1000);
    } catch(error) {
      if (token===query) reset('目录不可用 · '+error.message);
    }
  }

  async function choose(item) {
    if (!page || historical) return;
    canvas.cancelPlacement();
    clearTimeout(polling);
    if (['PLANNING','QUEUED'].includes(result?.state)) states.delete(selected.id);
    selected=item;hits=hover=null;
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
          const receipt = submitted.then(() => send('choose',{...ref,placement_id:item.id}));
          submitted = receipt.catch(()=>{});
          reply = await receipt;
        } else reply = await send('progress',ref);
        if (result?.request_id!==request_id || historical) return;
        if (reply.catalog_id!==ref.catalog_id || reply.placement_id!==item.id ||
            reply.request_id!==request_id || !Object.hasOwn(statuses,reply.state)) throw Error('结果与选位不符');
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
    if (page.offset) load(0);
    else render();
  };
  previous.onclick = () => load(page.offset-25);
  next.onclick = () => load(page.offset+25);
  const layer = placementLayer(canvas, matches => {
    if (!page || historical) return;
    if (matches.length===1) choose(matches[0]);
    else {hits=matches.sort((a,b)=>a.rank-b.rank);render();list.scrollTop=0}
  });
  canvas.drawPlacements = xy => layer(xy,visible(),selected,page?.recommended_id,hover,result,historical);
  return {
    reset,
    open(call) {
      reset();
      session=call;
      panel.hidden=false;
      describe('正在载入放置候选…');
      load(0);
    }
  };
}
