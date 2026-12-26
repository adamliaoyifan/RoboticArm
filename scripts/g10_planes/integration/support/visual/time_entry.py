"""Time fully painted local reviews, with the same Firefox and viewport on all sides."""
import asyncio
from hashlib import sha256
import json
from pathlib import Path
from statistics import median
import sys
from time import monotonic

from g10_planes.f06e.firefox import firefox

from .check_entry import AFTER_PAINT, navigate, size


async def sample(page, folder, trial, directed):
    start = monotonic()
    await navigate(page, folder, f'?trial={trial}')
    ready = await page.evaluate("""(async()=>{"""+AFTER_PAINT+"""
      const field=!!get('directions');
      const legend=field?get('legend'):document.querySelector('.sceneFoot .legend');
      const painted=id=>{
        const c=get(id);
        return c.width>0 && c.height>0 && c.getContext('2d').getImageData(c.width/2,c.height/2,1,1).data[3]>0;
      };
      return [painted('world'),painted('footprint'),legend.clientWidth>0,get('ghost').checked,
              box.options.length,field?get('metrics').innerText.includes('15.86%'):get('ratio').innerText==='39.85%'];
    })()""")
    opened = monotonic()-start
    assert ready == [True, True, True, True, 15, True]
    selector = '[data-case=deep]' if directed else '[data-pose=WDH]'
    switched, title, ratio = await page.evaluate("""(async()=>{
      const t=performance.now();
      document.querySelector('"""+selector+"""').click();
      """+AFTER_PAINT+"""
      const field=!!get('directions');
      return [performance.now()-t,field?get('positionTitle').innerText:get('poseTitle').innerText,
              field?get('metrics').innerText:get('ratio').innerText];
    })()""")
    assert ('HWD 90°' in title and '39.85%' in ratio) if directed else ('WDH' in title and ratio == '15.86%')
    return dict(open_s=opened, switch_ms=switched, selection=title)


async def compare(out, base, parent):
    folders = dict(base=base, parent=parent, archive=out/'old-view', directed=out/'new-view')
    trials = []
    payloads = {}
    async with firefox(out) as page:
        await size(page, 1440, 900)
        for i in range(6):
            group = list(folders)
            if i and i % 2 == 0:
                group.reverse()
            for name in group:
                result = await sample(page, folders[name], i, name == 'directed')
                if not i and name != 'directed':
                    payload = await page.evaluate('JSON.stringify(data)')
                    payloads[name] = sha256(payload.encode()).hexdigest()
                trials.append(dict(version=name, trial=i, **result))
                (out/'times.json').write_text(json.dumps(trials, indent=2, ensure_ascii=False))
                print(name, i, result, flush=True)
    (out/'archive-data.json').write_text(json.dumps(payloads, indent=2))
    assert len(set(payloads.values())) == 1
    summary = {}
    for name in folders:
        summary[name] = {}
        for metric in ('open_s', 'switch_ms'):
            values = [r[metric] for r in trials if r['version'] == name and r['trial']]
            summary[name][metric] = dict(min=min(values), median=median(values), max=max(values))
    (out/'timing-summary.json').write_text(json.dumps(summary, indent=2))
    for metric, limit in [('open_s', 5), ('switch_ms', 500)]:
        for candidate in ('archive', 'directed'):
            assert summary[candidate][metric]['max'] <= limit
        for ref in ('base', 'parent'):
            assert summary['archive'][metric]['median'] <= 1.10*summary[ref][metric]['median']


if __name__ == '__main__':
    asyncio.run(compare(*(Path(a).resolve() for a in sys.argv[1:])))
