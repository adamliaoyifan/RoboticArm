"""Firefox checks for directed entry replay and its independent E2 cell oracle."""
from hashlib import sha256
import json

from g10_planes.f06e.firefox import firefox

AFTER_PAINT = """await document.fonts.ready;
await new Promise(done=>requestAnimationFrame(()=>requestAnimationFrame(done)));"""

# Record actual chart paint calls, excluding the single background rectangle.
INSTALL = """(()=>{
 const codes={'#00f4da':'c','#ffd267':'b','#486886':'l','#c296ff':'u','#ff4069':'a',
              '#22e4a2':'c','#5c7796':'l','#ffb450':'u','#3ef497':'p','#344b66':'s'};
 const ctx=get('footprint').getContext('2d');
 const paint=ctx.fillRect.bind(ctx);
 window.paints='';
 ctx.fillRect=(...args)=>{
   window.paints+=codes[ctx.fillStyle]||'?';
   paint(...args);
 };
})()"""

READ = """(()=>{
 const field=!!get('directions');
 const trace=field?get('trace').textContent:'';
 const title=field?get('positionTitle').innerText:get('poseTitle').innerText;
 return {title, trace, location:get('location').innerText, base:current.base, extent:current.extent,
         key:field?current.key:data.cases[box.value].name+'/'+current.pose,
         status:field?get('status').innerText:'', attachment:field?get('center').ariaPressed:null,
         mask:window.paints.slice(1), overflow:document.documentElement.scrollWidth>innerWidth,
         areas:field?get('areas').innerText:'', metrics:field?get('metrics').innerText:''};
})()"""


async def navigate(page, folder, query=''):
    await page.call('browsingContext.navigate', context=page.context,
                    url=(folder/'R1948.html').as_uri()+query, wait='complete')


async def size(page, width, height):
    await page.call('browsingContext.setViewport', context=page.context,
                    viewport=dict(width=width, height=height), devicePixelRatio=1)


async def action(page, code):
    return await page.evaluate('(()=>{window.paints="";'+code+';return '+READ+'})()')


def compare(state, oracle, field):
    key = state['key']
    mask = state.pop('mask')
    expected = oracle[key]
    if field:
        assert expected['id'] in state['trace'] and expected['grid'] in state['trace']
        assert f"{expected['pose']} {expected['yaw']}°" in state['title']
        assert '全部拒绝' in state['status'] and state['attachment'] == 'true'
        location = state['location'].replace(',', '')
        assert f"{expected['bottom']:g} mm" in location and f"{expected['inward']:g} mm" in location
        assert state['base'] == expected['base'] and state['extent'] == expected['extent']
        for mm in ('0', '20'):
            pct = expected['areas'][mm]*1e8/(expected['extent'][0]*expected['extent'][1])
            assert abs(float(state['metrics'].split('%')[int(mm == '20')].split()[-1])-pct) <= .005001
        expected = expected['mask']
    assert not state['overflow']
    assert mask == expected, (key, len(mask), len(expected), mask[:50], expected[:50])
    return dict(cells=len(mask), sha256=sha256(mask.encode()).hexdigest(), **state)


async def matrix(page, folder, field, width, height):
    await size(page, width, height)
    await navigate(page, folder)
    await page.evaluate('(async()=>{'+AFTER_PAINT+'})()')
    await page.evaluate(INSTALL)
    oracle = json.loads((folder/'oracle.json').read_bytes())
    results = {}
    requests = 0
    assert await page.evaluate('box.options.length') == 15
    for box_index in range(15):
        await page.evaluate(f"(()=>{{box.value={box_index};box.dispatchEvent(new Event('change'))}})()")
        for i in range(9 if field else 4):
            group = 'directions' if field else 'poses'
            state = await action(page, f"get('{group}').children[{i}].click()")
            requests += 1
            count = await page.evaluate("get('position').options.length") if field else 1
            for j in range(count):
                if j:
                    state = await action(page, f"position.value={j};position.dispatchEvent(new Event('change'))")
                results[state['key']] = compare(state, oracle, field)
    assert results.keys() == oracle.keys()
    assert requests == (135 if field else 60)
    assert await page.evaluate("performance.getEntriesByType('resource').length") == 0
    (folder/f'partitions-{width}.json').write_text(json.dumps(results, ensure_ascii=False))
    print(width, requests, 'requests,', len(results), 'exact masks,',
          sum(r['cells'] for r in results.values()), 'cells, 0 external resources', flush=True)


OFFSET_PIXELS = """(()=>{
 const width=world.clientWidth,height=world.clientHeight;
 const cam=project(view,width,height,current);
 const center=[405,610,1020];
 const [x,y]=cam.point(center[0]-20,center[1],center[2]);
 const color=world.getContext('2d').getImageData(Math.round(x*world.width/width),Math.round(y*world.height/height),1,1).data;
 return color[0]>230 && color[1]<168 && color[2]<118;
})()"""


async def examples(page, out, width):
    async def click(selector):
        return await action(page, f'document.querySelector("{selector}").click()')

    async def capture(name):
        await page.evaluate('(async()=>{'+AFTER_PAINT+'})()')
        assert await page.evaluate('document.documentElement.scrollWidth<=innerWidth')
        await page.screenshot(out/f'{name}-{width}.png')

    await click('[data-case=entry]')
    for index, shift in [(0, '-20'), (1, '+20')]:
        state = await click(f'#directions button:nth-child({index+1})')
        assert state['base'] == [130, 410, 770]
        assert '15.86%' in state['metrics'] and '52.32%' in state['metrics']
        assert '254 cm²' in state['areas'] and '795 cm²' in state['areas']
        assert shift in await page.evaluate("get('offset').innerText")
        assert '超界' in await page.evaluate("get('reach').innerText")
        if not index:
            await capture('entry')
        assert await page.evaluate("get('ghost').checked")
        changed = await click('#offset')
        assert changed['base'] == state['base'] and changed['mask'] == state['mask']
        assert await page.evaluate("get('reach').innerText.includes('仅释放姿态有逆解')")
        await capture('offset-'+str(index))
        top = await click('[data-view=top]')
        assert top['mask'] == state['mask']
        assert await page.evaluate(OFFSET_PIXELS)
        if not index:
            await capture('entry-top')
            await click('#ghost')
            assert not await page.evaluate(OFFSET_PIXELS)
            await click('#ghost')
        await click('[data-view=close]')
    deep = await click('[data-case=deep]')
    assert 'HWD 90°' in deep['title'] and '1,067.71' in await page.evaluate("get('reach').innerText")
    await capture('deep')
    await click('[data-view=top]')
    await capture('deep-top')
    opposite = await click('#directions button:nth-child(8)')
    assert 'HWD 270°' in opposite['title'] and opposite['base'] == deep['base']
    assert '38.91' in await page.evaluate("get('reach').innerText")
    await click('[data-view=close]')
    await click('[data-view=full]')
    await capture('full')
    await click('[data-view=close]')
    guard = await click('[data-case=guard]')
    assert '缺证' in guard['status'] and guard['mask'].count('u') == 1
    await capture('guard')
    positive = await click('[data-case=proved]')
    assert '受控通过' in positive['status'] and '85.45%' in positive['metrics']
    assert positive['mask'].count('u') == 0 and '1,880 cm²' in positive['areas']
    assert guard['base'] == positive['base'] and positive['mask'].count('p') == guard['mask'].count('c')
    await capture('proved')
    assert await page.evaluate("performance.getEntriesByType('resource').length") == 0
    assert await page.evaluate("""(()=>{
        const p={base:[0,0,0],extent:[10,10,100]};
        const before=tops[0];
        tops[0]=1;
        const above=areas(p).above;
        p.base[2]=10;
        tops[0]=0;
        const free=areas(p).lower;
        tops[0]=255;
        const unknown=areas(p).unknown;
        tops[0]=before;
        return above===100 && free===100 && unknown===100;
    })()""")


async def check_entry(out):
    old = out.parent/'old-view'
    async with firefox(out) as page:
        try:
            for width, height in [(1440, 900), (390, 844)]:
                await matrix(page, old, False, width, height)
                await matrix(page, out, True, width, height)
                await examples(page, out, width)
        except Exception:
            await page.screenshot(out/'failure.png')
            state = await page.evaluate('document.body.innerText')
            (out/'failure.txt').write_text(state)
            raise
