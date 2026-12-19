"""Exercise the real G7 canvas and filtered catalog pages on frozen R1948 data."""
import asyncio
import json
from pathlib import Path
import sys

from aiohttp import web
from aiohttp.test_utils import TestServer
from firefox import firefox
from review import CASES, load, site


@web.middleware
async def compression(request, handler):
    # Match StudyPage.handle's negotiated compression for the local review server.
    response = await handler(request)
    if request.path == '/catalog':
        response.enable_compression()
    return response


# Observe the canvas projection and actual direction label at the end of a draw.
# Do not override the projection, the hit regions or the submitted item IDs.
PROBE = """(()=>{
    window.el=s=>document.querySelector('iframe').contentDocument.querySelector(s);
    window.items=()=>[...el('#choices').querySelectorAll('.choice')];
    window.click=s=>el(s).click();
    window.pick=p=>click('#pose-filters [data-pose-id="'+p+'"]');
    window.active=p=>el('#pose-filters [aria-pressed=true]')?.dataset.poseId===p;
    const c=el('#world'), frame=c.ownerDocument.defaultView, ctx=c.getContext('2d');
    const draw=c.drawPlacements, text=ctx.fillText;
    let xy,label;
    ctx.fillText=function(...args){
        if(args[0].startsWith('#'))label=args[0];
        return text.apply(this,args);
    };
    c.drawPlacements=function(project){
        xy=project;label='';
        return draw(project);
    };
    window.selectFrame=(id,expected)=>new Promise((resolve,reject)=>{
        const button=items().find(b=>b.dataset.id===id);
        const timer=setTimeout(()=>reject(Error('No draw for '+id)),3000);
        const start=performance.now();
        frame.addEventListener('live-drawn',()=>{
            clearTimeout(timer);
            const ms=performance.now()-start;
            const selected=el('.choice[aria-pressed=true]')?.dataset.id;
            if(selected!==id || label!==expected || el('#selection').dataset.state!=='UNVERIFIED')
                reject(Error(JSON.stringify({id,selected,label,expected})));
            else resolve(ms);
        },{once:true});
        button.click();
    });
    window.hit=point=>{
        const [x,y]=xy('world',point), r=c.getBoundingClientRect();
        const scale=Math.min(r.width/c.width,r.height/c.height);
        const clientX=r.left+r.width/2+(x-c.width/2)*scale;
        const clientY=r.top+r.height/2+(y-c.height/2)*scale;
        const frameRect=document.querySelector('iframe').getBoundingClientRect();
        return [x,y,Math.round(frameRect.left+clientX),Math.round(frameRect.top+clientY)];
    };
    window.lastPage=async id=>{
        let pages=0;
        while(items().at(-1).dataset.id!==id){
            if(el('#next-choices').disabled)throw Error('Unexpected last page');
            await new Promise(resolve=>{
                const observer=new MutationObserver(()=>{
                    if(items().length){observer.disconnect();resolve()}
                });
                observer.observe(el('#choices'),{childList:true});
                click('#next-choices');
            });
            pages++;
        }
        return pages;
    };
    performance.setResourceTimingBufferSize(8000);
    window.timePage=async (catalog_id,pose_id,offset,trial)=>{
        const url='/catalog?'+new URLSearchParams({case:picker.value,catalog_id,pose_id,offset,trial});
        const start=performance.now(), response=await fetch(url), page=await response.json();
        const ms=performance.now()-start;
        const entry=performance.getEntriesByName(response.url).at(-1);
        return {offset:page.offset,ids:page.items.map(row=>row.id),ms,
            encoding:response.headers.get('content-encoding'),bytes:entry.encodedBodySize};
    };
})()"""


async def select(browser, item):
    label = f"#{item['rank']} · {item['pose_id']} {item['heading']}°"
    return await browser.evaluate(f"selectFrame('{item['id']}',{json.dumps(label)})")


async def overlap(browser, item, image):
    x, y, left, top = await browser.evaluate(f"hit({json.dumps(item['center'])})")
    projected = [x, y]
    await browser.call('input.performActions', context=browser.context, actions=[dict(
        type='pointer', id='mouse', parameters=dict(pointerType='mouse'), actions=[
            dict(type='pointerMove', x=left, y=top, duration=0, origin='viewport'),
            dict(type='pointerDown', button=0), dict(type='pointerUp', button=0)])])
    await browser.wait("!!el('#choices .group')")
    ids = await browser.evaluate("items().map(b=>b.dataset.id)")
    assert item['id'] in ids and len(ids) >= 2
    if image:
        await browser.screenshot(image)
    await select(browser, item)
    return dict(projected=projected, hit_ids=ids, chosen=item['id'])


async def exercise(browser, out, prefix, catalog, pose):
    rows = catalog['groups'][pose]
    await browser.evaluate(f"pick('{pose}')")
    await browser.wait(f"active('{pose}') && items().length==={min(5, len(rows))}")
    assert await browser.evaluate("items().map(b=>b.dataset.id)") == [r['id'] for r in rows[:5]]
    sample = dict(case=prefix, pose=pose, count=len(rows), page=[], highlight_ms=[],
                  path='not_evaluated', warmups=1)
    for trial in range(6):
        offset = 25 if trial % 2 and len(rows) > 25 else 0
        page = await browser.evaluate(f"timePage('{catalog['catalog_id']}','{pose}',{offset},{trial})")
        assert page['offset'] == offset
        assert page.pop('ids') == [r['id'] for r in rows[offset:offset+25]]
        assert page['encoding'] and page['bytes'] > 0
        if trial:
            sample['page'].append(page)
        if rows:
            ms = await select(browser, rows[(trial + 1) % 2])
            if trial:
                sample['highlight_ms'].append(ms)
    if rows:
        assert rows[0]['heading'] + 180 == rows[1]['heading']
        sample['first'] = await overlap(browser, rows[0], out/f'{prefix}-{pose}-overlap.png')
        if len(rows) > 5:
            await browser.evaluate("click('#expand-choices')")
            await browser.wait(f"items().length==={min(25, len(rows))}")
            sample['turns'] = await browser.evaluate(f"lastPage('{rows[-1]['id']}')")
            assert sample['turns'] == (len(rows)-1)//25
        await select(browser, rows[-1])
        sample['last'] = await overlap(browser, rows[-1], None)
        if len(rows) > 25:
            await browser.evaluate("click('#prev-choices')")
            previous = rows[25*(sample['turns']-1)]['id']
            await browser.wait(f"items()[0]?.dataset.id==='{previous}'")
        if len(rows) > 5:
            await browser.evaluate("click('#expand-choices')")
            await browser.wait(f"items()[0]?.dataset.id==='{rows[0]['id']}' && items().length===5")
        await select(browser, rows[0])
        sample['highlight_p95_ms'] = max(sample['highlight_ms'])
    else:
        sample['empty'] = await browser.evaluate("el('#choices .empty').innerText")
        reasons = catalog['rejections'][pose]
        above = {key: n for key,n in reasons.items() if key != 'coverage' and n}
        if above:
            reason = max(above, key=above.get)
            assert reason in sample['empty'] and str(above[reason]) in sample['empty']
        sample['highlight_p95_ms'] = 'not_evaluated'
    sample['page_p95_ms'] = max(p['ms'] for p in sample['page'])
    sample['max_bytes'] = max(p['bytes'] for p in sample['page'])
    sample['status'] = 'pass' if (sample['page_p95_ms'] <= 250 and sample['max_bytes'] <= 256*1024
                                  and max(sample['highlight_ms'], default=0) <= 200) else 'fail'
    await browser.screenshot(out/f'{prefix}-{pose}.png')
    return sample


async def stale(browser, out, width, old, new):
    """Hold a real catalog response, replace the recorded input, then release it."""
    response = await browser.evaluate(f"""(async()=>{{
        const mismatch=await fetch('/catalog?case=P3-A&pose_id=ALL&offset=0&catalog_id={old}');
        const original=window.fetch;
        let ready;
        const held=new Promise(resolve=>ready=resolve);
        const gate=new Promise(resolve=>window.release=resolve);
        window.fetch=async(...args)=>{{
            const response=await original(...args);
            if(String(args[0]).includes('pose_id=WDH')){{ready();await gate}}
            return response;
        }};
        pick('WDH');
        await held;
        window.fetch=original;
        picker.value='P3-A';
        await show();
        return mismatch.status;
    }})()""")
    assert response == 409
    await browser.wait(f"items()[0]?.dataset.id==='{new}'")
    await browser.evaluate("release()")
    await asyncio.sleep(.12)
    assert await browser.evaluate(f"active('ALL') && items()[0]?.dataset.id==='{new}' && !el('.choice[aria-pressed=true]')")
    await browser.screenshot(out/f'{width}-stale.png')
    return dict(width=width, stale_status=response, late_response_discarded=True,
                new_id=new, stale_path_clear='not_evaluated')


async def matrix(root, out):
    app = site(root)
    app.middlewares.append(compression)
    samples = []
    async with TestServer(app) as server, firefox(out) as browser:
        try:
            for w,h in ((1440,900),(1024,768)):
                await browser.call('browsingContext.setViewport',context=browser.context,
                                   viewport={'width':w,'height':h},devicePixelRatio=1)
                await browser.navigate(str(server.make_url('/')))
                await browser.wait("!!document.querySelector('iframe').contentDocument.querySelector('#pose-filters button')")
                await browser.evaluate(PROBE)
                await browser.wait("el('#map').textContent.includes('R1948')")
                for name in CASES:
                    catalog,_ = load(root,name)
                    ids = catalog['groups']['ALL']
                    await browser.evaluate(f"(()=>{{picker.value='{name}';return show()}})()")
                    await browser.wait(f"items()[0]?.dataset.id==='{ids[0]['id']}' && !!el('#world').studySurface")
                    assert await browser.evaluate("items().length===5 && !el('#planning-limit').hidden")
                    for pose in ('WDH','DWH','WHD','HWD'):
                        sample = await exercise(browser, out, f'{w}-{name}', catalog, pose)
                        print(json.dumps(sample), flush=True)
                        samples.append(sample)
                new = load(root, CASES[0])[0]['groups']['ALL'][0]['id']
                print(json.dumps(await stale(browser, out, w, catalog['catalog_id'], new)), flush=True)
        except Exception:
            await browser.screenshot(out/'failure.png')
            (out/'failure.txt').write_text(str(await browser.evaluate(
                "[picker.value,document.querySelector('iframe').contentDocument.body.innerText]")))
            raise
    assert all(row['status'] == 'pass' for row in samples)


if __name__=='__main__':
    root,out=map(Path,sys.argv[1:])
    out.mkdir()
    asyncio.run(matrix(root,out))
