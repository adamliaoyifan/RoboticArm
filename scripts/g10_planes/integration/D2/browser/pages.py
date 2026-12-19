"""Measure the R1948 deployed catalog page and list selection through the next browser frame."""
import asyncio
import json
from pathlib import Path
import sys

from aiohttp.test_utils import TestServer
from browser import PROBE, compression
from firefox import firefox
from review import CASES, load, site

MEASURE = """async ({catalog,pose,count,ids,labels})=>{
  const frame=()=>new Promise(r=>requestAnimationFrame(r));
  const samples=[];
  for(let i=0;i<32;i++){
    await frame();
    const start=performance.now();
    const page=await timePage(catalog,pose,0,i);
    await frame();
    const page_ms=performance.now()-start;
    if(!page.encoding || page.bytes<=0 || JSON.stringify(page.ids)!==JSON.stringify(ids))
      throw Error('Catalog changed');
    let highlight_ms=null;
    if(count){
      await frame();
      const then=performance.now(), id=ids[i%2];
      await selectFrame(id, labels[i%2]);
      await frame();
      if(el('.choice[aria-pressed=true]')?.dataset.id!==id || el('#selection').dataset.state!=='UNVERIFIED')
        throw Error('Missing selection');
      highlight_ms=performance.now()-then;
    }
    if(i) samples.push({page_ms,highlight_ms,fetch_ms:page.ms,bytes:page.bytes});
  }
  return samples;
}"""


async def run(root, out):
    app = site(root)
    app.middlewares.append(compression)
    async with TestServer(app) as server, firefox(out) as page:
        for w,h in ((1440,900),(1024,768)):
            await page.call('browsingContext.setViewport',context=page.context,
                            viewport={'width':w,'height':h},devicePixelRatio=1)
            await page.navigate(str(server.make_url('/')))
            await page.wait("!!document.querySelector('iframe').contentDocument.querySelector('#pose-filters button')")
            await page.evaluate(PROBE)
            await page.evaluate("performance.setResourceTimingBufferSize(2000)")
            await page.wait("el('#map').textContent.includes('R1948')")
            for case in CASES:
                cat,_ = load(root,case)
                await page.evaluate(f"(()=>{{picker.value='{case}';return show()}})()")
                await page.wait(f"items()[0]?.dataset.id==='{cat['groups']['ALL'][0]['id']}'")
                for pose in ('WDH','DWH','WHD','HWD'):
                    group = cat['groups'][pose]
                    await page.evaluate(f"pick('{pose}')")
                    await page.wait(f"active('{pose}') && items().length==={min(5,len(group))}")
                    request = dict(catalog=cat['catalog_id'],pose=pose,count=len(group),
                                   ids=[r['id'] for r in group[:25]],
                                   labels=[f"#{r['rank']} · {pose} {r['heading']}°" for r in group[:2]])
                    samples = await page.evaluate(f"({MEASURE})({json.dumps(request)})")
                    print(json.dumps(dict(w=w,case=case,pose=pose,count=len(group),
                                          mask=cat['catalog_id'],samples=samples)),flush=True)
                    for s in samples:
                        assert 0 < s['bytes'] <= 256*1024
                        assert 0 <= s['fetch_ms'] <= s['page_ms'] <= 250
                        assert s['highlight_ms'] is None if not group else 0 < s['highlight_ms'] <= 200


if __name__ == '__main__':
    root,out=map(Path,sys.argv[1:])
    out.mkdir()
    asyncio.run(run(root, out))
