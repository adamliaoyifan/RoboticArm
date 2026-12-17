"""Replay captured catalogs through the deployed placement panel on loopback."""
import argparse
import json
from pathlib import Path
import struct
from types import SimpleNamespace

from aiohttp import web
from packing_review.study_catalog_page import catalog_page
from packing_review.study_dashboard import digest, load_catalog

WEB = Path(__file__).resolve().parents[3]/'deployment_ws/scripts/orin_web_lite'
CASES = ('P3-A', 'P3-B', 'P1-A', 'P1-B')
NOTICE = '离线预扫描 · 缺少配套吸附观测和关节起点，仅可查看目标位置'
ASSETS = ('placement.css', 'world.js', 'render.js', 'placement.js', 'placement_layer.js')


def load(root, name):
    folder = root/digest(name)
    view = SimpleNamespace(session_id=name, version=1)
    result = SimpleNamespace(visualization_ref=f'{folder.name}/summary.json', diagnostic='OFFLINE')
    return load_catalog(root, view, result), json.loads((folder/'panel.json').read_bytes())


def site(root):
    catalogs = {name: load(root, name) for name in CASES}
    frame = json.dumps(dict(reason='无关节反馈', cloud='R1948 · 11,309 个 OCC 列顶点', bytes=0,
                           detection=dict(reason='归档尺寸 · 无实时箱体反馈'))).encode()
    app = web.Application()

    async def route(req):
        path = req.match_info['asset']
        if not path:
            return web.FileResponse(Path(__file__).with_name('review.html'))
        if path == 'world':
            return web.FileResponse(WEB/'world.html')
        if path in ASSETS:
            return web.FileResponse(WEB/path)
        if path == 'live/model':
            return web.FileResponse(root/'model.json')
        if path == 'live/mesh':
            return web.Response(body=b'')
        if path == 'live/frame':
            return web.Response(body=struct.pack('<I', len(frame))+frame)
        if path in ('panel', 'catalog') and req.query.get('case') in catalogs:
            cat, panel = catalogs[req.query['case']]
            if path == 'panel':
                return web.json_response(panel)
            if req.query.get('catalog_id') not in ('', cat['catalog_id']):
                raise web.HTTPConflict()
            try:
                page = catalog_page(cat, int(req.query['offset']), req.query['pose_id'],
                                    planning_unavailable=NOTICE)
            except (KeyError, ValueError):
                raise web.HTTPBadRequest() from None
            return web.json_response(page)
        raise web.HTTPNotFound()

    app.router.add_get('/{asset:.*}', route)
    return app


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('folder', type=Path)
    parser.add_argument('--port', type=int, default=8071)
    args = parser.parse_args()
    web.run_app(site(args.folder), host='127.0.0.1', port=args.port)
