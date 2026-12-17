"""Build the self-contained G10 plane inspector from one offline replay."""

import json
from pathlib import Path

import numpy as np

_MAPS = ('height_m', 'labels', 'residual_mm', 'sigma_mm', 'count', 'reference_m')


def render(folder: Path) -> None:
    """Write index.html with row-major numeric grids and explicit nulls for gaps."""
    data = {}
    with np.load(folder / 'maps.npz', allow_pickle=False) as maps:
        for key in _MAPS:
            grid = maps[key]
            if grid.shape != (197, 149):
                raise ValueError(f'{key} shape {grid.shape}, expected (197, 149) in [y,x] order')
            data[key] = np.where(np.isfinite(grid), grid, None).ravel().tolist()
    data['planes'] = json.loads((folder / 'planes.json').read_text(encoding='utf-8'),
                                parse_constant=lambda _: None)
    payload = json.dumps(data, allow_nan=False, separators=(',', ':')).replace('<', r'\u003c')
    (folder / 'index.html').write_text(_PAGE.replace('__DATA__', payload), encoding='utf-8')


_PAGE = r"""<!doctype html>
<html lang="zh-CN">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>G10 · Livox 平面复核</title>
<style>
*{box-sizing:border-box}
body{margin:auto;padding:20px;max-width:1030px;color:#142f3c;background:#f2f5f6;
     font:14px/1.55 system-ui,"Microsoft YaHei",sans-serif;font-variant-numeric:tabular-nums}
header,nav,.row{display:flex;align-items:center;justify-content:space-between;gap:8px;flex-wrap:wrap}
h1,h2,p,dl,dd{margin:0}
h1{font-size:clamp(21px,3vw,28px);letter-spacing:.02em}
h2{font-size:16px}
p,dt,small{color:#536b76}
small{font-size:13px}
.tag{padding:4px 10px;border-radius:5px;font-weight:600;background:#d9eee8;color:#116754}
nav{justify-content:flex-start;margin:16px 0 12px}
button,select{color:inherit;background:white;font:inherit;border:1px solid #cbd7dc;border-radius:7px;
              padding:7px 13px;cursor:pointer}
button:hover,select:hover{border-color:#128075}
button[aria-pressed=true]{background:#086961;color:white;border-color:#086961}
button:disabled{opacity:.55;cursor:default}
button[data-map=reference_m]{border-style:dashed}
label{margin-left:auto;cursor:pointer}
input{accent-color:#086961;vertical-align:middle}
main{display:grid;grid-template-columns:1fr 345px;gap:16px;align-items:start}
section,figure{background:white;border:1px solid #dce4e7;border-radius:12px;padding:16px;margin:0}
figure{background:#122632;color:#eef6f8;border:0}
figure small{color:#b7cccf}
#stage{position:relative;width:min(100%,max(310px,49vh));margin:12px auto}
canvas{display:block;width:100%;height:auto;background:#283d49;cursor:crosshair}
#roi,#marker{position:absolute;pointer-events:none}
#roi{border:2px dashed white;box-shadow:0 0 0 1px #142f3c,inset 0 0 0 1px #142f3c}
#marker{width:13px;height:13px;transform:translate(-50%,-50%);border-radius:50%;
        border:2px solid white;box-shadow:0 0 0 1px #09151c,inset 0 0 0 1px #09151c}
#scale{display:inline-block;flex:1;height:10px;border-radius:3px}
.swatch{display:inline-flex;align-items:center;gap:6px}
.swatch::before{content:"";width:12px;height:12px;border-radius:2px;background:var(--color)}
#legend{font-size:13px;margin:0 auto 8px;gap:6px}
aside{display:grid;gap:12px}
select{width:100%;margin:10px 0 4px}
dl{display:grid;grid-template-columns:auto 1fr;gap:6px 10px;margin-top:10px}
dd{text-align:right;font-weight:550}
#clear{padding:3px 10px}
#location{margin-top:6px}
#note{margin-top:10px;color:#3b5964}
#limits{border-left:4px solid #db9937;background:#fffaf0}
@media(max-width:750px){
  body{padding:12px}
  main{grid-template-columns:1fr}
  button{padding:6px 10px}
  #stage{width:min(100%,44vh)}
  aside{gap:10px}
}
</style>
<header><h1>G10 · Livox 平面复核</h1><span class="tag">离线 · 只读</span></header>
<p id="summary"></p>
<nav aria-label="图层">
  <button data-map="height_m">实测高度</button>
  <button data-map="labels">平面编号</button>
  <button data-map="residual_mm">拟合残差</button>
  <button data-map="sigma_mm">观测离散度</button>
  <button data-map="count">回波数</button>
  <button data-map="reference_m">预扫描 R1948</button>
  <label><input type="checkbox" id="showROI" checked> 历史候选区</label>
</nav>
<main>
<figure>
  <div class="row"><h2 id="title"></h2><small>↑ +Y　→ +X</small></div>
  <div id="stage">
    <canvas id="map" tabindex="0" aria-label="ULD 俯视图，用方向键移动选点"></canvas>
    <div id="roi"></div><div id="marker" hidden></div>
  </div>
  <div id="legend" class="row"></div>
  <div class="row"><span class="swatch" style="--color:#364957" id="unknown"></span>
    <small>149 × 197 格 · 10 mm / 格</small></div>
  <small id="roiLegend">虚线框为历史候选区　X [27, 63)　Y [41, 94)</small>
</figure>
<aside>
  <section>
    <div class="row"><h2 id="selection">栅格读数</h2><button id="clear" disabled>取消固定</button></div>
    <p id="location">悬停查看，点击固定，方向键移动。</p>
    <dl>
      <dt>Livox 高度</dt><dd id="height"></dd>
      <dt>主层回波数</dt><dd id="returns"></dd>
      <dt>观测离散度 σ</dt><dd id="sigma"></dd>
      <dt>有符号残差</dt><dd id="residual"></dd>
      <dt>预扫描 R1948 高度</dt><dd id="reference"></dd>
    </dl>
    <p id="note"></p>
  </section>
  <section>
    <h2 id="planeTitle">Livox 平面</h2>
    <select id="planeList" aria-label="定位 Livox 平面"><option value="">按编号定位平面</option></select>
    <dl>
      <dt>高度</dt><dd id="planeHeight"></dd>
      <dt>栅格数</dt><dd id="cells"></dd>
      <dt>均方根残差</dt><dd id="rms"></dd>
      <dt>峰谷差</dt><dd id="pv"></dd>
      <dt>倾角</dt><dd id="tilt"></dd>
      <dt>法向量</dt><dd id="normal"></dd>
    </dl>
  </section>
  <section id="limits">
    <h2>读图说明</h2>
    <p>高度以 ULD 底板为零。R1948 含历史数据和录制之后的观测，仅供对照，不能作为本次回放的真值。</p>
    <p>离散度反映观测波动，不能代表绝对精度。未知格不能视为空闲。平面拟合不证明承重或放置可行性。</p>
  </section>
</aside>
</main>
<script type="application/json" id="data">__DATA__</script>
<script>
'use strict';
const $ = id => document.getElementById(id);
const data = JSON.parse($('data').textContent);
const planes = new Map(data.planes.map(p => [p.plane_id, p]));
const W = 149, H = 197, pixels = 8;
const canvas = $('map'), ctx = canvas.getContext('2d');
canvas.width = W * pixels;
canvas.height = H * pixels;
// Row zero is the lower edge. The ULD grid starts at (-745, -985) mm.
const pct = x => (100 * x) + '%';
Object.assign($('roi').style, {left:pct(27/W), top:pct(1-94/H), width:pct((63-27)/W), height:pct((94-41)/H)});
const finite = Number.isFinite;
const mm = x => finite(x) ? x.toFixed(2) + ' mm' : '—';
const height = x => finite(x) ? mm(1000*x) : '—';
const observed = data.height_m.filter(finite);
$('summary').textContent = 'Livox 回放　' + observed.length.toLocaleString() + ' 格测得高度 · ' + planes.size + ' 个拟合平面';
for (const p of data.planes) {
  const label = 'P' + p.plane_id + '　' + p.cells + ' 格　' + height(p.height_m);
  $('planeList').add(new Option(label, p.plane_id));
}
$('planeList').disabled = !planes.size;

const missing = '#364957', unassigned = '#94a4ac';
const relief = ['#35449c','#1086b3','#16b4a9','#a2d977','#ffe78b'];
const magnitude = ['#323063','#8f3d94','#ea6e65','#ffe589'];
const signed = ['#2161c3','#e4f3f4','#d63616'];
const heights = observed.concat(data.reference_m.filter(finite)).map(v => v*1000);
const low = heights.length ? Math.floor(Math.min(...heights)) : 0;
const high = heights.length ? Math.max(low+1, Math.ceil(Math.max(...heights))) : 1;
const layers = {
  height_m: ['Livox · 实测高度', '两张高度图共用毫米色标。格心坐标相对 ULD 原点。'],
  labels: ['Livox · 平面编号', '颜色区分编号。固定一个平面可突出显示其实际轮廓。'],
  residual_mm: ['Livox · 有符号残差', '蓝色为负，红色为正。没有拟合残差的格子留灰。'],
  sigma_mm: ['Livox · 观测离散度 σ', '单位为毫米。请结合回波数判断观测波动。'],
  count: ['Livox · 回波数', '主高度层的回波数量。回波多不代表该处一定平整。'],
  reference_m: ['R1948 · 预扫描高度', '与 Livox 共用毫米色标。平面属性仅来自 Livox。']
};
let layer = 'height_m', pinned = -1;

function planeColor(id) {
  return 'hsl(' + (id * 137.508 % 360) + ' 66% 61%)';
}

function colorScale() {
  const legend = $('legend');
  if (layer === 'labels') {
    legend.innerHTML = '<span class="swatch" style="--color:#94a4ac">已测高，未分配</span><span>彩色为各拟合平面</span>';
    return (id, i) => !finite(data.height_m[i]) ? missing : id ? planeColor(id) : unassigned;
  }
  const isHeight = layer === 'height_m' || layer === 'reference_m';
  const isResidual = layer === 'residual_mm';
  const isCount = layer === 'count';
  const values = data[layer].filter(finite).map(Math.abs).sort((a,b) => a-b);
  if (!values.length) {
    legend.textContent = '本层无有效数据';
    return () => missing;
  }
  // Limit tail compression for spread and residuals. Exact values remain inspectable.
  const max = values[values.length-1];
  const p98 = values[Math.floor(0.98*(values.length-1))];
  const end = isHeight ? high : Math.ceil(p98 || max || 1);
  const start = isHeight ? low : isResidual ? -end : 0;
  const clipped = !isHeight && end < max;
  const colors = isHeight ? relief : isResidual ? signed : magnitude;
  const unit = isCount ? ' 次' : ' mm';
  legend.innerHTML = '<span>' + (clipped && isResidual ? '≤ ' : '') + start + unit +
    '</span><span id="scale"></span><span>' + (clipped ? '≥ ' : '') + end + unit + '</span>';
  $('scale').style.background = 'linear-gradient(to right,' + colors.join(',') + ')';
  const rgb = colors.map(c => [1,3,5].map(k => parseInt(c.slice(k,k+2),16)));
  return v => {
    if (!finite(v) || (isCount && !v)) return missing;
    const fraction = ((isHeight ? v*1000 : v) - start)/(end-start);
    const at = Math.min(1, Math.max(0, fraction)) * (rgb.length-1);
    const a = Math.min(Math.floor(at), rgb.length-2);
    const color = rgb[a].map((c,j) => Math.round(c+(at-a)*(rgb[a+1][j]-c)));
    return 'rgb(' + color + ')';
  };
}

function draw() {
  const color = colorScale();
  const focus = layer !== 'reference_m' && data.labels[pinned];
  for (let i=0; i<W*H; i++) {
    ctx.fillStyle = color(data[layer][i], i);
    const x = (i%W)*pixels, y = (H-1-Math.floor(i/W))*pixels;
    ctx.fillRect(x, y, pixels, pixels);
    if (!focus || data.labels[i] !== focus) continue;
    // Outline only exposed edges, preserving interior holes and the color scale.
    ctx.fillStyle = 'white';
    if (i%W === 0 || data.labels[i-1] !== focus) ctx.fillRect(x, y, 2, pixels);
    if (i%W === W-1 || data.labels[i+1] !== focus) ctx.fillRect(x+pixels-2, y, 2, pixels);
    if (data.labels[i+W] !== focus) ctx.fillRect(x, y, pixels, 2);
    if (data.labels[i-W] !== focus) ctx.fillRect(x, y+pixels-2, pixels, 2);
  }
}

function inspect(i) {
  const x = i%W, y = Math.floor(i/W);
  $('marker').hidden = i < 0;
  $('marker').style.left = pct((x+0.5)/W);
  $('marker').style.top = pct(1-(y+0.5)/H);
  $('selection').textContent = i < 0 ? '栅格读数' : (pinned < 0 ? '查看' : '固定') + '格 (' + x + ', ' + y + ')';
  $('location').textContent = i < 0 ? '悬停查看，点击固定，方向键移动。' :
    '格心 X ' + (10*x-740) + ' mm　Y ' + (10*y-980) + ' mm';
  $('height').textContent = height(data.height_m[i]);
  $('returns').textContent = data.count[i] ?? '—';
  $('sigma').textContent = mm(data.sigma_mm[i]);
  $('residual').textContent = mm(data.residual_mm[i]);
  $('reference').textContent = height(data.reference_m[i]);
  const p = planes.get(data.labels[i]);
  $('planeTitle').textContent = 'Livox 平面' + (p ? ' P' + p.plane_id :
    i < 0 ? '' : finite(data.height_m[i]) ? ' · 未分配' : ' · 未知');
  $('planeHeight').textContent = height(p?.height_m);
  $('cells').textContent = p?.cells ?? '—';
  $('rms').textContent = mm(p?.rms_mm);
  $('pv').textContent = mm(p?.peak_to_valley_mm);
  $('tilt').textContent = finite(p?.tilt_deg) ? p.tilt_deg.toFixed(2) + '°' : '—';
  $('normal').textContent = p?.normal?.every(finite) ? p.normal.map(v => v.toFixed(3)).join(', ') : '—';
}

function pin(i) {
  const last = data.labels[pinned];
  pinned = i;
  $('clear').disabled = i < 0;
  $('planeList').value = data.labels[i] || '';
  inspect(i);
  if (last !== data.labels[i] && layer !== 'reference_m') draw();
}

function choose(key) {
  layer = key;
  document.querySelectorAll('[data-map]').forEach(b => b.setAttribute('aria-pressed', b.dataset.map === key));
  $('title').textContent = layers[key][0];
  $('note').textContent = layers[key][1];
  $('unknown').textContent = key === 'count' ? '无回波或未知' : '本层无数据';
  draw();
}

function cell(event) {
  const box = canvas.getBoundingClientRect();
  const x = Math.floor(W*(event.clientX-box.left)/box.width);
  const y = H-1-Math.floor(H*(event.clientY-box.top)/box.height);
  return x>=0 && x<W && y>=0 && y<H ? y*W+x : -1;
}
canvas.onpointermove = e => { if (pinned < 0) inspect(cell(e)); };
canvas.onpointerleave = () => inspect(pinned);
canvas.onclick = e => pin(cell(e));
canvas.onkeydown = e => {
  if (e.key === 'Escape') return pin(-1);
  const step = {ArrowLeft:-1, ArrowRight:1, ArrowUp:W, ArrowDown:-W}[e.key];
  if (!step) return;
  e.preventDefault();
  const i = pinned < 0 ? Math.floor(W*H/2) : pinned;
  const next = i + step;
  if (next>=0 && next<W*H && Math.abs(next%W-i%W)<=1) pin(next);
};
$('planeList').onchange = e => pin(e.target.value ? data.labels.indexOf(Number(e.target.value)) : -1);
$('clear').onclick = () => pin(-1);
$('showROI').onchange = () => { $('roi').hidden = $('roiLegend').hidden = !$('showROI').checked; };
document.querySelectorAll('[data-map]').forEach(b => b.onclick = () => choose(b.dataset.map));
inspect(-1);
choose(layer);
</script>
</html>
"""
