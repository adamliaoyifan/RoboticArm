"""Check real local HTML with the repository's isolated Firefox driver."""
import asyncio
import json
from pathlib import Path
import sys

from g10_planes.f06e.firefox import firefox

COVERAGE = """(() => {
  const results = [];
  for(const item of data.cases)for(const p of Object.values(item.poses)){
    const values={contact:0, lower:0, unknown:0};
    eachCell(p,(a,b,c,d,key)=>{values[key]+=(c-a)*(d-b)});
    if(Object.keys(values).some(key=>Math.abs(values[key]-p[key])>1e-6))
      throw Error('Browser contact mismatch');
    results.push([item.name,p.pose,values]);
  }
  return results;
})()"""


async def check(out):
    async with firefox(out) as page:
        async def size(width, height):
            await page.call('browsingContext.setViewport', context=page.context,
                            viewport=dict(width=width,height=height), devicePixelRatio=1)
            await asyncio.sleep(.35)
            assert await page.evaluate('document.documentElement.scrollWidth<=innerWidth')

        async def capture(name):
            await asyncio.sleep(.25)
            await page.screenshot(out/(name+'.png'))

        async def click(selector):
            await page.evaluate(f'document.querySelector({json.dumps(selector)}).click()')

        await size(1440,900)
        await page.call('browsingContext.navigate',context=page.context,
                        url=(out/'R1948.html').as_uri(),wait='complete')
        await page.wait('document.querySelector("#ratio").innerText==="39.85%"')
        coverage = await page.evaluate(COVERAGE)
        assert len(coverage) == 60
        assert coverage[3] == ['carryon','HWD',dict(contact=54800,lower=68900,unknown=13800)]
        assert await page.evaluate("document.querySelector('#box').options.length") == 15
        await capture('R1948')
        await click('#compare')
        await size(1520,1100)
        await capture('compare')
        assert await page.evaluate("Array.from(document.querySelectorAll('.tile strong'),n=>n.textContent)") == [
            '15.86%','24.05%','24.07%','39.85%']
        await click('.tile:last-child')
        await size(1440,900)
        await click('[data-view=full]')
        await capture('full')
        await click('[data-view=top]')
        await click('#ghost')
        await capture('top')
        await click('#ghost')
        await click('[data-view=close]')
        for pose, value in zip(('WDH','DWH','WHD','HWD'), ('15.86%','24.05%','24.07%','39.85%')):
            await click(f'[data-pose={pose}]')
            assert await page.evaluate('document.querySelector("#ratio").textContent') == value
        await page.evaluate("(()=>{box.value='10';box.dispatchEvent(new Event('change'))})()")
        assert await page.evaluate("current.pose==='HWD' && box.selectedOptions[0].text.includes('R08')")
        await click('#plus')
        assert await page.evaluate('view.zoom>1')
        await click('#reset')
        assert await page.evaluate('view.zoom===1')
        await size(390,844)
        await capture('mobile')
        assert await page.evaluate("performance.getEntriesByType('resource').length") == 0
        (out/'coverage.json').write_text(json.dumps(coverage,indent=2))
        print('Firefox passed 60 footprints, 4 orientations, 3 views, 15 options and offline replay')


if __name__ == '__main__':
    out = Path(sys.argv[1]).resolve()
    if out.name == 'new-view':
        from .check_entry import check_entry
        asyncio.run(check_entry(out))
    else:
        asyncio.run(check(out))
