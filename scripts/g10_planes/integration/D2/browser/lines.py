"""Exercise the deployed canvas on D1's independently checked F06F results."""
import asyncio
from hashlib import sha256
import json
from pathlib import Path
import struct
import sys
from types import SimpleNamespace

from aiohttp import web
from aiohttp.test_utils import TestServer
from firefox import firefox
from luggage_description import scene_tf_config_utils as scene
from packing_review.study_dashboard import load_catalog, load_path
from packing_review.study_catalog_page import catalog_page
import yaml

ASSETS = ('placement.css', 'world.js', 'render.js', 'placement.js', 'placement_layer.js')
ROOT = Path.cwd()/'deployment_ws/scripts/orin_web_lite'


def recorded(base):
    data = {row['label']:row for row in map(json.loads, (base/'cases.jsonl').read_text().splitlines())}
    result = data['WDH']
    root = base/'study'
    session = result['session_id']
    folder = root/sha256(session.encode()).hexdigest()
    summary = json.loads((folder/'summary.json').read_bytes())
    catalog = load_catalog(root, SimpleNamespace(session_id=session, version=result['version']),
                           SimpleNamespace(visualization_ref=f'{folder.name}/summary.json',
                                           diagnostic=summary['diagnostic']))
    results = {}
    for name in ('WDH', 'WHD'):
        row = data[name]
        assert row['session_id'] == session and row['catalog_id'] == catalog['catalog_id']
        report = json.loads((root/row['summary']).read_bytes())
        assert row['placement_id'] == catalog['groups'][name][0]['id']
        if name == 'WDH':
            assert report['diagnostic'] == 'STUDY_CANDIDATE_VERIFIED'
            for mode in ('compressed', 'exact'):
                assert report['validation'][mode]['certificate_id']
            path = load_path(root, report, SimpleNamespace(visualization_ref=row['summary']))
            assert path['path'] == json.loads((root/row['summary']).with_name('path.json').read_bytes())
        else:
            assert not report['path'] and report['diagnostic'].startswith('LOCAL_EVIDENCE_REFUSED')
            path = {}
        results[name] = dict(state='VERIFIED' if path else 'FAILED', diagnostic=report['diagnostic'],
                             placement_id=row['placement_id'], pose_id=name, heading=row['heading'],
                             catalog_id=row['catalog_id'], session_id=session, version=row['version'], **path)
    config = yaml.safe_load((base/'fixture_scene.yaml').read_bytes())
    hull = scene.container_inner_geometry(config)
    assert config['static_transforms'][0]['translation'] == [0.,0.,0.]
    assert config['static_transforms'][0]['rotation_rpy'] == [0.,0.,0.]
    identity = [1,0,0,0,0,1,0,0,0,0,1,0]
    model = dict(hull=scene.container_inner_hull_edges_in_container(config),
                 aperture=scene.container_opening_aperture_corners_in_container(config),
                 origin=[-.8,-.8,.6], shape=[160,160], resolution=.01, height=1., parts=[],
                 reference=dict(armMissing=True, matrices=dict(world=identity, elfin_base_link=identity,
                                                               container_link=identity)))
    return catalog, results, model


def site(base):
    cat, replies, model = recorded(base)
    frame = json.dumps(dict(reason='隔离夹具回放', cloud='无在线点云', bytes=0,
                            detection=dict(reason='F06F 合成箱体'))).encode()
    app = web.Application()

    async def route(req):
        path = req.match_info['path']
        if not path:
            return web.FileResponse(Path(__file__).with_name('lines.html'))
        if path == 'world':
            return web.FileResponse(ROOT/'world.html')
        if path in ASSETS:
            return web.FileResponse(ROOT/path)
        if path == 'live/model':
            return web.json_response(model)
        if path == 'live/mesh':
            return web.Response(body=b'')
        if path == 'live/frame':
            return web.Response(body=struct.pack('<I',len(frame))+frame)
        if path == 'catalog':
            data = catalog_page(cat, int(req.query['offset']), req.query['pose_id'])
        elif path == 'reply':
            data, = [r for r in replies.values() if r['placement_id'] == req.query['placement_id']]
        else:
            raise web.HTTPNotFound()
        response = web.json_response(data)
        response.enable_compression()
        return response

    app.router.add_get('/{path:.*}', route)
    return app, replies


async def run(base, out, candidate):
    app, replies = site(base)
    async with TestServer(app) as server, firefox(out) as browser:
        for width, height in ((1440,900),(1024,768)):
            await browser.call('browsingContext.setViewport',context=browser.context,
                               viewport=dict(width=width,height=height),devicePixelRatio=1)
            await browser.navigate(str(server.make_url('/')))
            try:
                await browser.wait("!!window.controller && !!document.querySelector('iframe').contentDocument.querySelector('.choice')")
                await browser.evaluate("setup()")
                await browser.wait("el('#scale').textContent.includes('m')")
                await browser.evaluate("filterPose('WDH')")
                assert await browser.evaluate("first()") == replies['WDH']['placement_id']
                for i in range(32):
                    sample = await browser.evaluate('measure()')
                    print(json.dumps(dict(width=width, run=i, **sample)), flush=True)
                    assert sample['strokes'] == 6 and sample['correct'] and sample['cleared']
                    assert max(sample['clear_ms'], sample['paint_ms']) <= 200
                await browser.screenshot(out/f'{width}-verified.png')
                if candidate:
                    await browser.evaluate('delayed()')
                    await browser.screenshot(out/f'{width}-stale.png')
                    await browser.evaluate('disconnect()')
                    await browser.screenshot(out/f'{width}-offline.png')
                    await browser.evaluate('expire()')
                    await browser.screenshot(out/f'{width}-expired.png')
                    print(json.dumps(dict(width=width, delayed='discarded', failed='clear',
                                          disconnected='clear', expired='clear')), flush=True)
            except Exception:
                await browser.screenshot(out/f'{width}-failure.png')
                raise


if __name__ == '__main__':
    base, out = map(Path, sys.argv[1:3])
    out.mkdir()
    asyncio.run(run(base, out, sys.argv[3]=='X'))
