"""Render a self-contained R1948 P3 report from scored F06A candidate files."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np


VOLUME_SHAPE_ZYX = (159, 197, 149)
UNKNOWN, FREE, OCCUPIED, INACTIVE = range(4)
PAGE = '''<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>R1948 · P3 离线对照</title>
<style>
body{background:#101a25;color:#ebeff4;font:16px system-ui;margin:2em auto;max-width:960px;padding:0 1em}
h1{font-size:1.45em}small,p{color:#bdd0df}b{color:#ffcb7b}select{padding:6px;background:#213c55;color:white;font:inherit;margin:0 8px 6px 0}
section{display:flex;gap:1.2em}article{flex:1;min-width:0}canvas{width:100%;max-height:66vh;object-fit:contain;object-position:left;display:block}
h2{font-size:1em}output{display:block;margin:.5em 0;color:#acede4;font-size:14px}
</style>
<h1>R1948　P3 高程与箱底候选</h1>
<p>10 mm 栅格　X 向右，Y 向上　·　<b>仅离线假设，不可执行</b></p>
<select id="variant"><option value="stress47">47 列修订</option><option value="paired26">26 列修订</option></select>
<select id="box"><option value="A">A　521 × 357 mm</option><option value="B">B　472 × 337 mm</option></select>
<select id="angle"><option value="-1">全部朝向</option><option value="0">0° / 180°</option><option value="90">90° / 270°</option></select>
<section><article><h2>原始预扫描</h2><canvas id="orig" width="596" height="788"></canvas><output id="left"></output></article>
<article><h2>修订后</h2><canvas id="rev" width="596" height="788"></canvas><output id="right"></output></article></section>
<small>青绿为 750–770 mm，橙色高于 770 mm，蓝色为较低占用，深灰为未知列，浅灰为自由列。粉色标出修订涉及的列。白框为当前筛选下排名第一的箱底栅格范围。各方向按共享箱底去重。</small>
<script>
const data=DATA, get=id=>document.getElementById(id);
function draw(id,side,scene,delta) {
 const ctx=get(id).getContext('2d');
 scene.top.forEach((h,i)=>{
   ctx.fillStyle=h===-2?'#101a25':h===-1?'#344354':h===0?'#abb9c7':h>77?'#e8a150':h>=75?'#1cb398':'#396da0';
   ctx.fillRect(i%149*4,(196-Math.floor(i/149))*4,4,4);
 });
 ctx.fillStyle='#ff579c';
 for (const [x,y] of delta) ctx.fillRect(x*4+1,(196-y)*4+1,2,2);
 const angle=Number(get('angle').value), rows=scene[get('box').value].filter(a=>angle<0||a[4]===angle);
 get(side).textContent=rows.length+' 个候选';
 if (!rows.length) return;
 const [x,y,w,h,a,p]=rows[0];
 ctx.strokeStyle='#fff';ctx.lineWidth=3;ctx.strokeRect(x*4,(197-y-h)*4,w*4,h*4);
 get(side).textContent+=' · '+a+'° / '+(a+180)+'° · 预计覆盖 '+p+'%';
}
function update(){
 const revised=data[get('variant').value];
 draw('orig','left',data.P3,revised.delta);draw('rev','right',revised,revised.delta);
}
for(const id of ['variant','box','angle'])get(id).onchange=update;
update();
</script></html>'''


def ranked_windows(path):
    rows = []
    for placement in json.loads(path.read_text(encoding='utf-8'))['ranked']:
        window = placement['window']
        rows.append([
            window['x'], window['y'], window['width'], window['depth'],
            window['angle'], round(100 * placement['coverage'], 2),
        ])
    return rows


def scene(candidate, original, variant, expected_columns):
    volume = original.copy()
    marked = set()
    if expected_columns:
        with (candidate / f'{variant}-delta.csv').open(newline='') as stream:
            for row in csv.DictReader(stream):
                x, y, z = (int(row[key]) for key in ('x', 'y', 'z'))
                before, after = int(row['before']), int(row['after'])
                if not (0 <= x < volume.shape[2] and 0 <= y < volume.shape[1]):
                    raise ValueError(f'Column outside R1948 at {(x, y)}')
                if not (77 <= z < 98 and volume[z, y, x] == before == OCCUPIED and after == FREE):
                    raise ValueError(f'Unexpected {variant} voxel delta at {(x, y, z)}')
                volume[z, y, x] = after
                marked.add((x, y))
    if len(marked) != expected_columns:
        raise ValueError(f'{variant} changed {len(marked)} columns, expected {expected_columns}')

    heights = np.arange(1, volume.shape[0] + 1)[:, None, None]
    top = np.where(volume == OCCUPIED, heights, 0).max(axis=0)
    top[(top == 0) & (volume == UNKNOWN).any(axis=0)] = -1
    top[(volume == INACTIVE).all(axis=0)] = -2
    return {
        'top': top.ravel().tolist(),
        'delta': sorted(marked),
        'A': ranked_windows(candidate / f'{variant}-A-rank.json'),
        'B': ranked_windows(candidate / f'{variant}-B-rank.json'),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('candidate', type=Path, help='Scored F06A candidate directory')
    candidate = parser.parse_args().candidate.resolve()

    original = np.fromfile(candidate / 'native.bin', dtype=np.uint8).reshape(VOLUME_SHAPE_ZYX)
    cases = {
        'P3': scene(candidate, original, 'P3', 0),
        'paired26': scene(candidate, original, 'paired26', 26),
        'stress47': scene(candidate, original, 'stress47', 47),
    }
    destination = candidate.parent / 'p3.html'
    destination.write_text(
        PAGE.replace('DATA', json.dumps(cases, separators=(',', ':'))), encoding='utf-8'
    )
    print('手动打开', destination.as_uri())


if __name__ == '__main__':
    main()
