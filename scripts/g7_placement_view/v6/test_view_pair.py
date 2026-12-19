"""Browser to native directed planning on the G7 synthetic two-arrival workload."""
import asyncio
from hashlib import sha256
import json
from time import monotonic
from types import SimpleNamespace

import pytest
import yaml
from scipy.spatial.transform import Rotation
from aiohttp.test_utils import TestServer

from firefox import firefox
from packing_review.study_web import LocalWeb, serve
from study_web import create_app
from test_chain import BrowserRun
from test_plus import run_pair, observer_owner, prepare_stack, native_stack, pickup_detector, render
from plus_directed import DirectedCapture, audit_path
from check_browser import wait_world, OPTIONS


async def choose(page, out, selector, name):
    start = monotonic()
    await page.evaluate(f"""w.querySelector('{selector}').click()""")
    await page.wait("""['VERIFIED','FAILED'].includes(w.querySelector('#selection').dataset.state)""", 40)
    await page.evaluate('new Promise(r=>requestAnimationFrame(()=>requestAnimationFrame(()=>r(true))))')
    elapsed = monotonic()-start
    state = await page.evaluate("""({item:w.querySelector('.choice[aria-pressed=true]')?.dataset.id,
      state:w.querySelector('#selection').dataset.state, label:w.querySelector('#selection').innerText})""")
    state.update(seconds=elapsed)
    (out/(name+'.json')).write_text(json.dumps(state,ensure_ascii=False))
    await page.screenshot(out/(name+'.png'))
    assert elapsed <= 35, state
    return state


async def drive(backend, x, y):
    out = backend.directory
    nx, ny, _ = backend.capture.captured.volume.dimensions_xyz
    # The isolated observer uses its own transform, not the site's container origin.
    world=backend.read().evidence.world_from_container
    t,q=world.translation,world.rotation
    config=yaml.safe_load(OPTIONS.scene.read_text())
    container=next(r for r in config['static_transforms'] if r['child']=='container_link')
    container.update(translation=[t.x,t.y,t.z],
                     rotation_rpy=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_euler('xyz').tolist())
    scene=out/'test_scene.yaml'
    scene.write_text(yaml.safe_dump(config))
    options = SimpleNamespace(scene=scene, observer=OPTIONS.observer, prescan=None)
    async with TestServer(create_app(LocalWeb(out),options)) as server, firefox(out) as page:
        await page.navigate(str(server.make_url('/')))
        try:
            await page.wait('!document.getElementById("studyViews").hidden')
            await page.evaluate(f"""(()=>{{
              const flat=document.getElementById('elevation'),r=flat.getBoundingClientRect();
              flat.dispatchEvent(new MouseEvent('click',{{clientX:r.left+({x}+.5)*r.width/{nx},
                clientY:r.bottom-({y}+.5)*r.height/{ny},bubbles:true}}));
            }})()""")
            await page.wait('!document.getElementById("confirm").disabled')
            assert not backend.responses
            await page.screenshot(out/'selected.png')
            start=monotonic()
            await page.evaluate('document.getElementById("confirm").click()')
            await wait_world_after_confirm(page)
            duration=monotonic()-start
            selected=backend.read()
            assert selected.selected.face_id == str(backend.capture.surface.plane_id[y,x])
            text=await page.evaluate('document.getElementById("studyReport").textContent')
            (out/'browser.json').write_text(json.dumps(dict(seconds=duration,text=text,
                face=selected.selected.face_id,session=selected.session_id),ensure_ascii=False))
            await page.screenshot(out/'report.png')
            assert len(backend.responses)==1 and duration<=35
            assert '不可执行' in text and text.count('NATIVE_RECHECK_VERIFIED')==6
            catalog=backend.catalog
            ids=await page.evaluate("Array.from(w.querySelectorAll('.choice'),el=>el.dataset.id)")
            assert ids[:5]==[r['id'] for r in catalog['items'][:5]]
            assert catalog['recommended_id'] in ids
            await page.evaluate("w.querySelector('#expand-choices').click()")
            winner=await choose(page,out,'.choice[data-best]','winner')
            assert winner['item']==catalog['recommended_id'] and winner['state']=='VERIFIED',winner
            other=await choose(page,out,'.choice:not([data-best])','alternative')
            assert other['item'] and other['item']!=winner['item']
            return backend.responses[0].result
        except Exception:
            await page.screenshot(out/'failure.png')
            text=await page.evaluate("""[document.body.innerText,document.getElementById('study-world')
                ?.contentDocument?.body?.innerText]""")
            (out/'failure.json').write_text(json.dumps(text,ensure_ascii=False))
            raise


async def wait_world_after_confirm(page):
    await page.wait('!document.getElementById("studyReport").hidden',45)
    await wait_world(page)


@pytest.mark.parametrize('prepare_stack', ['pickup_detector_observer'], indirect=True)
@pytest.mark.parametrize('observer_owner', [render], indirect=True)
def test_view_pair(prepare_stack, observer_owner, pickup_detector):
    f=prepare_stack
    seen=[]
    def interact(session,snapshot,surface,initial,fresh,directory,x,y):
        backend=BrowserRun(session,snapshot,surface,initial,fresh,directory)
        interact.validate_fresh=backend.validate_fresh
        # The original G7 test rig only supplies one initial and one confirmation sample.
        # Switch its sensor and service ports for subsequent, separately stamped choices.
        capture,submit=session._capture,session._submit
        requests=[]
        with DirectedCapture(f,pickup_detector,directory,initial) as adapter:
            def dispatch(wire):
                if not hasattr(wire,'placement_id'):
                    return submit(wire)
                requests.append((wire.request_id,wire.placement_id))
                return adapter.submit(wire)
            session._capture=lambda *args: adapter.capture(*args) if fresh else capture(*args)
            session._submit=dispatch
            with serve(directory,backend):
                result=asyncio.run(drive(backend,x,y))
        seen.append((session.read().session_id,snapshot.source.map_revision))
        assert len(requests)==2
        for (rid,pid),name in zip(requests,['winner','alternative'],strict=True):
            folder=(backend.root/result.visualization_ref).parent/'requests'/sha256(rid.encode()).hexdigest()
            report=json.loads((folder/'summary.json').read_text())
            screen=json.loads((directory/(name+'.json')).read_text())
            assert report['placement_id']==pid==screen['item']
            if screen['state']=='VERIFIED':
                assert report['diagnostic']=='STUDY_CANDIDATE_VERIFIED'
                count=audit_path(folder,f.params['robot_description'])
                print(directory.name,name,count,'TCP samples',screen['seconds'],'seconds',flush=True)
            else:
                assert report['diagnostic'] in screen['label'] and not report['path']
        return result

    run_pair(f,pickup_detector,interact=interact)
    assert len(seen)==2 and seen[0][0]!=seen[1][0] and seen[0][1]<seen[1][1]
