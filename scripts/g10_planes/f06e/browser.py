"""Browser-level proof. Capture actual flat pixels and invert projected OCC centers."""
import argparse
import asyncio
import json
import os
from pathlib import Path
import time
import traceback

from aiohttp.test_utils import TestServer
import numpy as np

from firefox import firefox
from replay_backend import Replay
from study_web import create_app


CLICK = """([x,y])=>new Promise((resolve,reject)=>{
  const flat=document.getElementById('elevation'),rect=flat.getBoundingClientRect();
  const clientX=rect.left+(x+.5)*rect.width/149,clientY=rect.bottom-(y+.5)*rect.height/197;
  const timer=setTimeout(()=>reject(Error(document.body.innerText)),5000);
  flat.addEventListener('study-paint',event=>{
    window.lastProjection=event.detail;
    requestAnimationFrame(()=>requestAnimationFrame(()=>{
      clearTimeout(timer);
      const entry=performance.getEntriesByType('resource').filter(e=>e.name.endsWith('/study/select')).at(-1);
      resolve({ms:performance.now()-start,clientX,clientY,rect:rect.toJSON(),
        bytes:entry.encodedBodySize,decoded:entry.decodedBodySize,
        flat:document.getElementById('flatSummary').textContent,
        occ:document.getElementById('occSummary').textContent});
    }));
  },{once:true});
  const start=performance.now();
  flat.dispatchEvent(new MouseEvent('click',{clientX,clientY,bubbles:true}));
})"""
PROJECTION = """(()=>{
  const canvas=document.getElementById('elevation'),w=canvas.width,h=canvas.height;
  const pixels=canvas.getContext('2d').getImageData(0,0,w,h).data;
  const flat=[];
  for(let y=0;y<197;y++)for(let x=0;x<149;x++){
    const offset=4*(Math.floor((196-y+.5)*h/197)*w+Math.floor((x+.5)*w/149));
    if(pixels[offset]===105&&pixels[offset+1]===247&&pixels[offset+2]===148)flat.push([x,y]);
  }
  return {flat,...lastProjection};
})()"""


def record(path, data):
    with path.open('a') as stream:
        print(json.dumps(dict(data, ns=time.monotonic_ns()), ensure_ascii=False), file=stream)


async def click(page, backend, face, out, label, check=True):
    cell = backend.center(face)
    event = await page.evaluate(f'({CLICK})({cell})')
    record(out/'events.jsonl', dict(event, label=label, face=face, cell=cell, calls=len(backend.calls)))
    assert event['flat'] == event['occ'] and event['flat'].startswith('面 '+face+' · '), event
    assert 0 < event['bytes'] <= 256*1024 and event['decoded'] < 4096, event
    if not check:
        return event['ms']
    data = await page.evaluate(PROJECTION)
    grid = backend.box.evidence.grid
    matrix = np.array(data['matrix']).reshape(3, 4)[:2]
    centers = np.array(data['centers'])
    rhs = centers[:, :2] - matrix[:, 3] - centers[:, 2:] * matrix[:, 2]
    xy = np.linalg.solve(matrix[:, :2], rhs.T).T
    occ = np.floor((xy-[grid.origin.x, grid.origin.y])/grid.resolution).astype(int)
    expected = np.argwhere(backend.mask(face))[:, ::-1]
    flat = np.array(data['flat'])
    np.savez_compressed(out/f'{label}.npz', expected=expected, flat=flat, occ=occ, matrix=matrix,
                        centers=centers, origin=[grid.origin.x, grid.origin.y], step=grid.resolution)
    np.testing.assert_array_equal(flat, expected)
    np.testing.assert_array_equal(occ, expected)


async def live(page, backend, out):
    await page.wait('!document.getElementById("studyViews").hidden')
    await page.screenshot(out/'initial.png')
    await click(page, backend, '3', out, 'projection')
    await click(page, backend, '1', out, 'p1')
    await page.evaluate('document.getElementById("cancel").click()')
    await page.wait('document.getElementById("studyViews").hidden||document.getElementById("flatSummary").textContent.includes("请")')
    await page.wait('!document.getElementById("studyViews").hidden')
    await click(page, backend, '3', out, 'before-change')
    await page.screenshot(out/'normal.png')
    backend.box.evidence.restored_revision += 1
    await page.wait('document.getElementById("identity").textContent.includes("恢复 R1949")')
    await page.screenshot(out/'expired.png')
    assert await page.evaluate('document.getElementById("confirm").disabled')
    await click(page, backend, '3', out, 'after-change')
    assert not backend.calls
    await page.evaluate('(()=>{const b=document.getElementById("confirm");b.click();b.click()})()')
    await page.wait('!document.getElementById("studyReport").hidden')
    assert backend.calls == ['capture', 'prepare'] and len(backend.confirmed) == 1
    assert backend.sent.selected.face_id == '3'
    await page.screenshot(out/'report.png')
    await page.call('browsingContext.reload', context=page.context, wait='complete')
    await page.wait('!document.getElementById("studyReport").hidden')
    assert await page.evaluate('document.getElementById("studyReport").textContent.includes("TEST_ONLY")')
    assert backend.calls == ['capture', 'prepare']
    record(out/'events.jsonl', dict(label='confirm', calls=backend.calls, face=backend.sent.selected.face_id))


async def run(out, phase, sample):
    backend = Replay(sample)
    async with TestServer(create_app(backend)) as server, firefox(out) as page:
        await page.navigate(str(server.make_url('/')))
        try:
            await page.wait('!document.getElementById("studyViews").hidden')
            record(out/'events.jsonl', dict(label='snapshot', sample=sample, data=await page.evaluate(
                '[innerWidth,innerHeight,devicePixelRatio,performance.getEntriesByType("resource")'
                '.find(e=>e.name.endsWith("/study/snapshot")).encodedBodySize]')))
            if phase == 'live':
                await live(page, backend, out)
            else:
                await click(page, backend, '3', out, 'warmup', False)
                for i in range(5):
                    for j in range(10):
                        await click(page, backend, ('1', '3')[j % 2], out, f'{sample}-{i}-{j}', False)
        except Exception:
            (out/'failure.log').write_text(traceback.format_exc())
            await page.screenshot(out/'failure.png')
            raise


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('out', type=Path)
    parser.add_argument('phase', choices=['live', 'perf'])
    parser.add_argument('sample', choices=['A', 'B'])
    args = parser.parse_args()
    asyncio.run(run(args.out, args.phase, args.sample))
