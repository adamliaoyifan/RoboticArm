"""Isolated browser checks for the study page, using labelled fixture data."""
import asyncio
import json
import os
from pathlib import Path
from types import SimpleNamespace

from aiohttp.test_utils import TestServer
from firefox import firefox
from replay_backend import Replay
from study_web import create_app
from browser import CLICK
from fixture import SCAN
from measure import measure

ROOT = Path(__file__).resolve().parents[3]
OPTIONS = SimpleNamespace(scene=ROOT/'src/luggage_description/config/scene_tf_site_20261210.yaml',
                          observer=ROOT/'src/uld_occ_observer/config/observer.yaml', prescan=SCAN)
FRAME = 'document.getElementById("study-world").contentDocument'


def candidate(i):
    x, y, z = -1.35+(i//2%4)*.31, -.35+(i//8)*.38, 1.37
    corners = [[x+a,y+b,z+c] for c in (-.10,.10) for a,b in
               ((-.15,-.18),(.15,-.18),(.15,.18),(-.15,.18))]
    if i%2:
        corners = [corners[j] for j in (2,3,0,1,6,7,4,5)]
    return dict(id=str(i), heading=180*(i%2), rank=i+1, center=[x,y,z], corners=corners,
                coverage=.9, margin_m=.1, production_reason='insufficient_support')


class ChoiceReplay(Replay):
    def __init__(self):
        super().__init__()
        self.replies = {}
        self.items = [candidate(i) for i in range(30)]
        self.history = False

    def candidate(self, op, *, session_id, version, catalog_id, **fields):
        identity = dict(session_id=session_id,version=version,catalog_id='fixture')
        if op == 'catalog':
            offset = fields['offset']
            return dict(identity, offset=offset, items=self.items[offset:offset+25],
                        total=len(self.items), recommended_id='0', recommended=self.items[0],
                        status='TEST_ONLY', historical=self.history)
        assert catalog_id == 'fixture'
        key = fields['request_id']
        if op == 'choose':
            self.replies[key] = fields['placement_id']
            return dict(identity, **fields, state='QUEUED')
        target = self.replies[key]
        reply = dict(identity,request_id=key,placement_id=target)
        if target == '1':
            return dict(reply, state='FAILED', diagnostic='COLLISION')
        if target == '2':
            return dict(reply, state='PLANNING')
        names = ['align','pick_contact','pick_lift','carry','place_release','place_retreat']
        xyz = [[-.1,0,1.6],[-.2,.1,.9],[-.2,.1,.7],[-.2,.1,1.85],
               [-1.35,-.35,1.85],[-1.35,-.35,1.47],[-1.35,-.35,1.85]]
        path = [dict(name=name,points=xyz[i:i+2]) for i,name in enumerate(names)]
        return dict(reply,state='VERIFIED',path=path)


async def wait_world(page):
    await page.wait(f'{FRAME}?.querySelector(".choice") != null', 12)
    await page.evaluate(f'window.w={FRAME}')
    await page.wait("!w.getElementById('connection').textContent.includes('加载') && "
                    "w.getElementById('scale').textContent.includes('m')", 15)


async def run(out, perf=False):
    backend = ChoiceReplay()
    async with TestServer(create_app(backend,OPTIONS)) as server, firefox(out) as page:
        await page.navigate(str(server.make_url('/')))
        try:
            await page.wait('!document.getElementById("studyViews").hidden')
            await page.evaluate('('+CLICK+')('+json.dumps(backend.center('3'))+')')
            await page.evaluate('document.getElementById("confirm").click()')
            await wait_world(page)
            assert await page.evaluate("w.querySelectorAll('.choice').length") == 5
            assert not backend.replies
            await page.screenshot(out/'initial.png')
            await page.evaluate("w.getElementById('expand-choices').click()")
            assert await page.evaluate("w.querySelectorAll('.choice').length") == 25
            await page.evaluate("w.getElementById('next-choices').click()")
            await page.wait("w.querySelector('[data-id=\"29\"]') != null")
            await page.evaluate("w.getElementById('expand-choices').click()")
            await page.wait("w.querySelectorAll('.choice').length===5")
            for idx, state in [(2,'PLANNING'),(1,'FAILED'),(0,'VERIFIED')]:
                await page.evaluate(f"""w.querySelector('[data-id="{idx}"]').click()""")
                await page.wait(f"""w.querySelector('#selection').dataset.state==='{state}'""")
                await page.screenshot(out/f'{state}.png')
            assert list(backend.replies.values()) == ['2','1','0']
            assert await page.evaluate("w.querySelector('#selection').innerText.includes('insufficient_support')")
            await page.evaluate("w.getElementById('top').click()")
            await asyncio.sleep(.3)
            await page.evaluate("""(()=>{
              const c=w.querySelector('#world'),r=c.getBoundingClientRect();
              const s=Math.min(r.width/c.width,r.height/c.height);
              const x=r.left+r.width/2+(-1.35+.8)*235*s, y=r.top+r.height/2+.35*235*s;
              for (const type of ['pointerdown','pointerup']) c.dispatchEvent(
                new w.defaultView.PointerEvent(type,{clientX:x,clientY:y,button:0}));
            })()""")
            await page.wait("w.querySelector('.group')!=null")
            assert len(backend.replies)==3
            await page.evaluate("""w.querySelector('[data-id="0"]').click()""")
            await page.wait("w.querySelector('#selection').dataset.state==='VERIFIED'")
            assert list(backend.replies.values())[-1]=='0' and len(backend.replies)==4
            if perf:
                await measure(page,out)
            backend.history=True
            await page.wait("w.querySelector('#selection').innerText.includes('历史')")
            assert await page.evaluate("w.querySelector('.choice').disabled")
            backend.box=None
            await page.wait("w.querySelectorAll('.choice').length===0")
            await page.screenshot(out/'invalidated.png')
        except Exception:
            await page.screenshot(out/'failure.png')
            (out/'diagnostic.txt').write_text(str(await page.evaluate(
                f"[document.body.innerText, {FRAME}?.body?.innerText]")))
            raise


if __name__=='__main__':
    import sys
    assert os.environ['ROS_LOCALHOST_ONLY']=='1' and os.environ['ROS_DOMAIN_ID'] in ('169','171')
    asyncio.run(run(Path(sys.argv[1]), 'perf' in sys.argv))
